"""Camera lap counter core: pure numpy, no ROS, no OpenCV.

The idea (the owner's): remember what the camera saw when the run started, then call it a lap
every time the camera sees that again. "Sees that again" is the cosine similarity of two small
grayscale thumbnails after removing each one's mean (that is the normalised cross-correlation
at zero shift, a dot product of two unit vectors). No markers, no map, no pose.

    ref = unit_signature(thumbnail of the first frame)
    sim = dot(unit_signature(thumbnail of this frame), ref)         # -1 .. 1

Why mean removal and unit norm: a brighter or darker room, auto exposure and a different gain
change a frame by `a * pixel + b`, and the similarity of `a * x + b` with `x` is exactly 1 for
a > 0. What is left is the structure of the scene, which is what repeats every lap.

Lap decision (every number is a LapConfig field, so a bag can be replayed to tune them):

  1. WAITING. No reference yet. The first frame after the car's speed reaches `start_speed_mps`
     (or the first frame after reset()) becomes the reference; lap 0 starts there.
  2. ARMED. After the start, and after every counted lap, the counter is disarmed until the
     similarity has dropped below `rearm_threshold`: the car has left the start line's view.
     Standing at the start, or creeping past it, can therefore never count twice.
  3. WINDOW. While armed, a frame with similarity >= `similarity_threshold` opens a window, but
     only if `min_lap_time_s` and `min_lap_distance_m` (odometry path length) have passed since
     the lap started. A window that opens before the gates pass is thrown away, whole.
  4. PEAK. The lap is recorded when the window closes (similarity back under the threshold, or
     `peak_window_max_s` elapsed), stamped at the frame with the highest similarity inside it,
     so the lap time does not depend on where in the bright part the threshold happens to sit.

Driving reference and the expected-line window (S4 2026-11-23, PLAN_PNP P5 2026-12-02, both
behind `driving_reference`, default off): the standing reference above stays exactly as it is. At
the close of lap 1 the signature of that lap's peak frame becomes a second, driving reference, and
from lap 2 the similarity is the larger of the two; each event says which one scored
(`reference`). Lap 1 is counted as above (threshold, 3 m gate). From lap 2 the threshold and the
rearm are not used; the lap length L is the median odometry distance of the last three laps the
camera counted, and:

  5. WINDOW (P5). A window opens once the lap has `lap_gate_ratio` x L of path (and
     `min_lap_time_s`) and closes at `window_close_ratio` x L. When it closes, the crossing is
     the highest similarity in it, if that is at least `window_floor`, is not the first sample of
     the window (a window that opens on a falling slope has its peak behind it), and a later
     sample of the window fell `peak_fall` below it. The event is published at the close, stamped
     at the peak frame: about (window_close_ratio - 1) x L after the line, 1.4 m on the 5.5 m
     loop (1.5 s at 0.9 m/s). Deciding earlier, at the first peak that falls, counts a lower
     early bump instead of the line on slow laps (replay of run 4, 2026-11-30). A car that
     stands (under 0.05 m/s) past the expected line in a window whose peak has fallen closes it
     at once: the last lap of a run, where the car stops after the line, is counted; a car that
     stops before the expected line (blocked) counts nothing.
  6. MISSED (P5). A window that closes with no such peak is a missed crossing: an event with
     `anchor: "odometry"`, placed at the window's best sample if that reached `window_floor`, else
     where the odometry expected the line (the first frame at L of path); the next lap is
     measured from there. It never enters the lap length, the best or the last lap time; the
     lap memory treats it as a doubtful lap. `missed_streak` counts them in
     a row (the monitor warns at two). Every event with the switch on says `anchor`: "camera" or
     "odometry".

Start stretch (2026-12-27, `start_stretch`, default off, needs `driving_reference`): a standing
reference that was aimed differently from the driving line never matches (runs of 2026-12-27: 0.61
to 0.77 on every lap). So the views along the first `stretch_end_m` of path are kept too, one per
`_STRETCH_STEP_M`. If lap 1 has not been counted by the standing reference, the mean similarity of
the latest stretch of driving against that first stretch (same spacing) is a lap 1 crossing once it
peaked at `stretch_threshold` or more and fell `_STRETCH_FALL` or `_STRETCH_PAST_M` of path went by.
The path of the lap is the distance between the two stretches, so the event is stamped where the car
passed the START, not where it was recognised, and the view there becomes the driving reference.
Lap 2 onwards is unchanged.

Heading turns (yaw rate integrated from odometry) are reported with each lap as a cross-check
only: a lap of an oval is about one turn. They never count or veto a lap.

Time is whatever clock the caller uses, in seconds, increasing (the node uses its ROS clock, the
replay tool the bag's log time). SI units throughout: seconds, metres, radians. No vehicle
constants live here.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, fields
from typing import Any

import numpy as np

STATE_WAITING = "waiting"
STATE_RUNNING = "running"
REFERENCE_STANDING = "standing"
REFERENCE_DRIVING = "driving"
ANCHOR_CAMERA = "camera"
ANCHOR_ODOMETRY = "odometry"
#: The lap length is the median of this many of the latest counted lap distances.
_LAP_LENGTH_LAPS = 3

_TWO_PI = 2.0 * math.pi
#: An odometry sample after a gap longer than this integrates over this much, not the gap.
_MAX_ODOM_DT_S = 0.5
#: P5: a car slower than this (wheel odometry) stands; an open window whose peak has already
#: fallen, with the car past the expected line, closes then instead of waiting for path that
#: never comes (the car stopped after the line at the end of a run). Same role as
#: `peak_window_max_s` for the lap 1 rule.
_STANDING_MPS = 0.05
#: Start stretch: path between two kept views, metres.
_STRETCH_STEP_M = 0.1
#: Start stretch: the match is over once it is this far below its peak, or this much path later.
_STRETCH_FALL = 0.10
_STRETCH_PAST_M = 0.5


@dataclass(frozen=True)
class LapConfig:
    """Tunable parameters. Defaults are for the 5 m indoor loop (docs/notes/track-session-*)."""

    #: Count a lap at a similarity peak at or above this.
    similarity_threshold: float = 0.80
    #: After a lap (or at the start) the similarity must first fall below this.
    rearm_threshold: float = 0.55
    #: Time floor between laps, seconds. Not the double-count guard (min_lap_distance_m is).
    min_lap_time_s: float = 2.0
    #: A lap cannot be shorter than this many metres of odometry path length.
    min_lap_distance_m: float = 3.0
    #: The run starts (reference captured) once the speed is at least this. <= 0: first frame.
    start_speed_mps: float = 0.3
    #: Thumbnail size the similarity is computed on.
    thumb_width_px: int = 64
    thumb_height_px: int = 48
    #: 3x3 binomial blur of the thumbnail before comparing (takes the edge off pixel noise).
    blur: bool = True
    #: A window still open after this long is closed at its peak (car parked at the line).
    peak_window_max_s: float = 2.0
    #: A reference whose pixel standard deviation (gray levels, 0..255) is below this is a blank
    #: frame (lens cap, camera starting up): refused, the next frame is tried.
    min_reference_std: float = 2.0
    #: A camera whose last processed frame is older than this is stale, and so are the wheel
    #: odometry samples (outside review of brief 51c): `freshness()` says so, `/lap/status` carries it.
    frame_stale_s: float = 1.0
    #: S4: a second, driving reference (the peak frame of lap 1) and a distance gate scaled to the
    #: lap length. Off: the registered 51c counter, unchanged.
    driving_reference: bool = False
    #: With driving_reference: from lap 2 the window opens at this times the lap length.
    #: 0.75 (decision 21's ratio, the S4 design) lets the cw alias through: it sits at 0.77 to 0.78
    #: of the lap. Replay on session 2 (docs/notes/lap-driving-reference-2026-11-23.md): 0.85.
    lap_gate_ratio: float = 0.85
    #: With driving_reference: the window closes at this times the lap length (PLAN_PNP P5).
    window_close_ratio: float = 1.25
    #: With driving_reference: a window peak below this is not a crossing (PLAN_PNP P5: the missed
    #: true peak of 2026-11-30 read 0.763; the highest non-crossing value in a window 0.61).
    window_floor: float = 0.70
    #: With driving_reference: a window peak counts once a later sample is this far below it.
    peak_fall: float = 0.15
    #: Lap 1 may also be counted by the first stretch of driving (needs driving_reference).
    start_stretch: bool = False
    #: The stretch, metres of path after the reference was captured. Its start leaves the standing
    #: view and the pull-away behind.
    stretch_begin_m: float = 0.5
    stretch_end_m: float = 2.5
    #: Mean similarity over the stretch that counts as the same stretch (2026-12-27 replay: the
    #: right place read 0.70 to 0.88, everywhere else on that track 0.31 or less).
    stretch_threshold: float = 0.60

    def validate(self) -> None:
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, float) and not math.isfinite(value):
                raise ValueError(f"{f.name} must be finite, got {value}")
        if not 0.0 < self.rearm_threshold < self.similarity_threshold <= 1.0:
            raise ValueError(
                "need 0 < rearm_threshold < similarity_threshold <= 1, got "
                f"rearm {self.rearm_threshold}, similarity {self.similarity_threshold}"
            )
        if self.min_lap_time_s < 0.0 or self.min_lap_distance_m < 0.0:
            raise ValueError("min_lap_time_s and min_lap_distance_m must be >= 0")
        if self.peak_window_max_s <= 0.0:
            raise ValueError("peak_window_max_s must be > 0")
        if self.thumb_width_px < 4 or self.thumb_height_px < 4:
            raise ValueError("the thumbnail must be at least 4 x 4 pixels")
        if self.min_reference_std < 0.0:
            raise ValueError("min_reference_std must be >= 0")
        if self.frame_stale_s <= 0.0:
            raise ValueError("frame_stale_s must be > 0")
        if not 0.0 < self.lap_gate_ratio <= 1.0:
            raise ValueError("lap_gate_ratio must be in (0, 1]")
        if not 1.0 < self.window_close_ratio <= 2.0:
            raise ValueError("window_close_ratio must be in (1, 2]")
        if not 0.0 < self.window_floor <= 1.0:
            raise ValueError("window_floor must be in (0, 1]")
        if not 0.0 < self.peak_fall < 1.0:
            raise ValueError("peak_fall must be in (0, 1)")
        if self.start_stretch and not self.driving_reference:
            raise ValueError("start_stretch needs driving_reference")
        if not 0.0 <= self.stretch_begin_m <= self.stretch_end_m - 5 * _STRETCH_STEP_M:
            raise ValueError("need 0 <= stretch_begin_m and at least 0.5 m of start stretch")
        if not 0.0 < self.stretch_threshold <= 1.0:
            raise ValueError("stretch_threshold must be in (0, 1]")

    @classmethod
    def field_names(cls) -> list[str]:
        return [f.name for f in fields(cls)]


@dataclass(frozen=True)
class LapEvent:
    lap: int
    #: Seconds between the previous crossing (or the reference capture for lap 1) and this one.
    lap_time_s: float
    best_lap_s: float
    peak_similarity: float
    #: Clock time of the frame with the peak similarity.
    crossing_time_s: float
    #: Odometry path length of this lap, metres.
    distance_m: float
    #: Signed heading turns of this lap from integrated yaw rate (1.0 = one full left turn);
    #: None when no yaw rate has been received.
    heading_turns: float | None
    #: Which reference scored the peak: "standing" (the frame at the start) or "driving" (the
    #: peak frame of lap 1). Only set (and only in to_dict) with `driving_reference` on, so the
    #: event of the default counter is unchanged.
    reference: str | None = None
    #: What placed the crossing (PLAN_PNP P5, only with `driving_reference`): "camera" (a
    #: similarity peak) or "odometry" (no counted peak in the window: a missed crossing, placed at
    #: the window's best sample or the expected line). None (and absent from to_dict) with the
    #: switch off.
    anchor: str | None = None

    @property
    def missed(self) -> bool:
        return self.anchor == ANCHOR_ODOMETRY

    def to_dict(self) -> dict[str, Any]:
        out = {
            "lap": self.lap,
            "lap_time_s": self.lap_time_s,
            "best_lap_s": self.best_lap_s,
            "peak_similarity": self.peak_similarity,
            "crossing_time_s": self.crossing_time_s,
            "distance_m": self.distance_m,
            "heading_turns": self.heading_turns,
        }
        if self.reference is not None:
            out["reference"] = self.reference
        if self.anchor is not None:
            out["anchor"] = self.anchor
        return out


# ------------------------------------------------------------------------------ image maths


def resize_area(gray: np.ndarray, width: int, height: int) -> np.ndarray:
    """Shrink a 2-D array to (height, width) by averaging the source pixels in each cell.

    Cells are the integer-edged bins `linspace(0, size, n + 1)`, so any source size works.
    A source smaller than the target in either direction is sampled nearest-neighbour there
    instead (nothing to average). float32 out.
    """
    if gray.ndim != 2:
        raise ValueError(f"expected a 2-D grayscale image, got shape {gray.shape}")
    src_h, src_w = gray.shape
    out = gray.astype(np.float32, copy=False)
    out = _shrink_axis(out, height, axis=0, size=src_h)
    out = _shrink_axis(out, width, axis=1, size=src_w)
    return out


def _shrink_axis(a: np.ndarray, n: int, axis: int, size: int) -> np.ndarray:
    if size < n:
        index = np.minimum((np.arange(n) * size) // n, size - 1)
        return np.take(a, index, axis=axis)
    if size == n:
        return a
    edges = np.linspace(0, size, n + 1).astype(np.int64)
    sums = np.add.reduceat(a, edges[:-1], axis=axis, dtype=np.float32)
    counts = np.diff(edges).astype(np.float32)
    shape = [1, 1]
    shape[axis] = n
    return sums / counts.reshape(shape)


def blur3(a: np.ndarray) -> np.ndarray:
    """Separable [1 2 1] / 4 blur with replicated edges."""
    p = np.pad(a, ((1, 1), (0, 0)), mode="edge")
    a = (p[:-2] + 2.0 * p[1:-1] + p[2:]) * 0.25
    p = np.pad(a, ((0, 0), (1, 1)), mode="edge")
    return (p[:, :-2] + 2.0 * p[:, 1:-1] + p[:, 2:]) * 0.25


def unit_signature(thumb: np.ndarray, min_std: float = 0.0) -> np.ndarray | None:
    """Zero-mean, unit-norm flat vector of a thumbnail, or None for a blank (flat) image."""
    v = thumb.astype(np.float32, copy=False).ravel()
    v = v - v.mean()
    norm = float(np.linalg.norm(v))
    std = norm / math.sqrt(v.size)
    if not math.isfinite(norm) or std <= max(min_std, 1e-6):
        return None
    return v / norm


def make_thumb(gray: np.ndarray, cfg: LapConfig) -> np.ndarray:
    """Gray image of any size -> the thumbnail (float32, before the blur)."""
    return resize_area(gray, cfg.thumb_width_px, cfg.thumb_height_px)


def signature_from_thumb(
    thumb: np.ndarray, cfg: LapConfig, min_std: float = 0.0
) -> np.ndarray | None:
    """Thumbnail -> the vector the similarity is a dot product of."""
    if cfg.blur:
        thumb = blur3(thumb)
    return unit_signature(thumb, min_std)


def make_signature(gray: np.ndarray, cfg: LapConfig, min_std: float = 0.0) -> np.ndarray | None:
    """Gray image of any size -> the vector the similarity is a dot product of."""
    return signature_from_thumb(make_thumb(gray, cfg), cfg, min_std)


# ---------------------------------------------------------------------------------- counter


class LapCounter:
    def __init__(self, cfg: LapConfig | None = None) -> None:
        self.cfg = cfg or LapConfig()
        self.cfg.validate()
        # Odometry survives reset(): the speed and the path length keep running.
        self.distance_m = 0.0
        self.speed_mps = 0.0
        self.yaw_rad = 0.0
        self.odom_seen = False
        self.yaw_seen = False
        self._last_x: float | None = None
        self._last_odom_t: float | None = None
        self._last_yaw_t: float | None = None
        # what the counter can say about its inputs (freshness()): they survive reset() except
        # the frames since it
        self.frame_seq = 0
        self.last_frame_t: float | None = None
        self.last_thumb: np.ndarray | None = None
        self.reset_id = 0
        self._initialised = False
        self.reset(capture_next_frame=False)
        self._initialised = True

    # ------------------------------------------------------------------ lifecycle

    def reset(self, capture_next_frame: bool = True) -> None:
        """Forget the reference and every count. The next frame becomes the new reference when
        `capture_next_frame` (the car is at the start line now), else the first frame after the
        car moves does."""
        if self._initialised:
            self.reset_id += 1
        self.frames_since_reset = 0
        self.state = STATE_WAITING
        self._capture_now = capture_next_frame
        self._ref: np.ndarray | None = None
        self._drive_ref: np.ndarray | None = None
        self._lap_distances: list[float] = []
        self.laps = 0
        self.last_lap_s: float | None = None
        self.best_lap_s: float | None = None
        self.similarity: float | None = None
        self._armed = False
        self._suppressed = False
        self._window: dict[str, Any] | None = None
        # start stretch: the first views, and the views of the latest path (one per step each)
        self._stretch: list[np.ndarray] = []
        self._recent: deque[dict[str, Any]] = deque()
        self._stretch_best: dict[str, Any] | None = None
        self._stretch_blocked = False
        self.stretch_similarity: float | None = None
        self._expect: dict[str, Any] | None = None  # P5: where the odometry put the line this lap
        self.missed_streak = 0
        self.missed_laps = 0
        self._lap_start_t = 0.0
        self._lap_start_dist = 0.0
        self._lap_start_yaw = 0.0
        self.start_time_s: float | None = None

    # ------------------------------------------------------------------ odometry

    def update_odom(self, t: float, speed_mps: float, x_m: float | None = None) -> None:
        """Wheel odometry: speed (m/s) and, if the source has it, the along-track coordinate
        (m). Path length grows by |delta x| (so reversing counts as distance too); without x it
        integrates |speed| over the time between samples. Non-finite inputs are ignored."""
        if not math.isfinite(speed_mps) or not math.isfinite(t):
            return
        self.odom_seen = True
        self.speed_mps = speed_mps
        if x_m is not None and math.isfinite(x_m):
            if self._last_x is not None:
                self.distance_m += abs(x_m - self._last_x)
            self._last_x = x_m
        elif self._last_odom_t is not None:
            self.distance_m += abs(speed_mps) * min(max(t - self._last_odom_t, 0.0), _MAX_ODOM_DT_S)
        self._last_odom_t = t

    def update_yaw_rate(self, t: float, yaw_rate_rps: float) -> None:
        """Yaw rate (rad/s, left positive) for the heading-turn diagnostic only."""
        if not math.isfinite(yaw_rate_rps) or not math.isfinite(t):
            return
        self.yaw_seen = True
        if self._last_yaw_t is not None:
            dt = min(max(t - self._last_yaw_t, 0.0), _MAX_ODOM_DT_S)
            self.yaw_rad += yaw_rate_rps * dt
        self._last_yaw_t = t

    # ------------------------------------------------------------------ frames

    def update_frame(self, t: float, gray: np.ndarray) -> LapEvent | None:
        """One camera frame (2-D uint8/float gray image of any size). Returns the lap event if
        this frame closed a lap window, else None."""
        if not math.isfinite(t):
            return None
        thumb = make_thumb(gray, self.cfg)
        self.last_thumb = thumb  # what /lap/thumb publishes (the node reads it, nothing else does)
        sig = signature_from_thumb(
            thumb, self.cfg, self.cfg.min_reference_std if self._ref is None else 0.0
        )
        return self.update_signature(t, sig)

    def update_signature(self, t: float, sig: np.ndarray | None) -> LapEvent | None:
        """Like update_frame for a signature already made with make_signature."""
        cfg = self.cfg
        self.frame_seq += 1  # a processed frame: the sequence only moves when images arrive
        self.frames_since_reset += 1
        self.last_frame_t = t
        if self.state == STATE_WAITING:
            if not (
                self._capture_now
                or cfg.start_speed_mps <= 0.0
                or self.speed_mps >= cfg.start_speed_mps
            ):
                return None
            if sig is None:  # a blank frame cannot be a reference
                return None
            self._ref = sig
            self.state = STATE_RUNNING
            self.start_time_s = t
            self._lap_start_t = t
            self._lap_start_dist = self.distance_m
            self._lap_start_yaw = self.yaw_rad
            self._armed = False
            self.similarity = 1.0
            return None

        assert self._ref is not None
        s = 0.0 if sig is None else float(np.dot(sig, self._ref))
        which = REFERENCE_STANDING
        if sig is not None and self._drive_ref is not None:
            s_drive = float(np.dot(sig, self._drive_ref))
            if s_drive > s:
                s, which = s_drive, REFERENCE_DRIVING
        self.similarity = s

        if self._window_mode():
            return self._window_step(t, s, sig, which)

        if cfg.start_stretch:
            event = self._stretch_step(t, sig)
            if event is not None:
                return event

        if self._window is not None:
            w = self._window
            if s > w["peak"]:
                w.update(peak=s, t=t, dist=self.distance_m, yaw=self.yaw_rad, sig=sig, ref=which)
            if s < cfg.similarity_threshold or t - w["open_t"] >= cfg.peak_window_max_s:
                return self._close_window()
            return None

        if s < cfg.similarity_threshold:
            self._suppressed = False
            if not self._armed and s < cfg.rearm_threshold:
                self._armed = True
            return None
        if not self._armed or self._suppressed:
            return None
        gates_ok = (t - self._lap_start_t >= cfg.min_lap_time_s) and (
            self.distance_m - self._lap_start_dist >= self.distance_gate_m()
        )
        if not gates_ok:
            self._suppressed = True  # the whole bright stretch is ignored, even if a gate opens
            return None
        self._window = {
            "open_t": t,
            "peak": s,
            "t": t,
            "dist": self.distance_m,
            "yaw": self.yaw_rad,
            "sig": sig,
            "ref": which,
        }
        return None

    def _stretch_step(self, t: float, sig: np.ndarray | None) -> LapEvent | None:
        """Lap 1 by the start stretch (see the module text). Works on path steps, not on frames:
        one view per `_STRETCH_STEP_M`, so speed does not change what is compared."""
        cfg = self.cfg
        if sig is None:
            return None
        dist = self.distance_m - self._lap_start_dist
        step = int(dist / _STRETCH_STEP_M)
        if self._recent and step <= self._recent[-1]["step"]:
            return None
        # a camera gap longer than a step repeats this view, so the spacing stays even
        first = step if not self._recent else self._recent[-1]["step"] + 1
        for k in range(first, step + 1):
            self._recent.append(
                {"step": k, "t": t, "dist": self.distance_m, "yaw": self.yaw_rad, "sig": sig}
            )
        begin = round(cfg.stretch_begin_m / _STRETCH_STEP_M)
        end = round(cfg.stretch_end_m / _STRETCH_STEP_M)
        keep = end + round(_STRETCH_PAST_M / _STRETCH_STEP_M) + 5
        while len(self._recent) > keep:
            self._recent.popleft()
        n = end - begin + 1
        if len(self._stretch) < n:
            if step >= end:
                by_step = {v["step"]: v["sig"] for v in self._recent}
                views = [by_step.get(k) for k in range(begin, end + 1)]
                self._stretch = [v for v in views if v is not None]
                if len(self._stretch) < n:  # a long camera gap in the stretch: no such reference
                    self._stretch = []
            return None
        if step - end < cfg.min_lap_distance_m / _STRETCH_STEP_M:
            return None
        latest = list(self._recent)[-n:]
        score = float(np.mean([np.dot(a, b["sig"]) for a, b in zip(self._stretch, latest)]))
        first_look = self.stretch_similarity is None
        self.stretch_similarity = score
        if first_look or self._stretch_blocked:
            # already matching at the shortest lap: the peak is behind it, that match is not a lap
            self._stretch_blocked = score >= cfg.stretch_threshold
            if self._stretch_blocked:
                return None
        best = self._stretch_best
        if score >= cfg.stretch_threshold and (best is None or score > best["peak"]):
            # the car passed the start `end` steps before this point
            at = next((v for v in self._recent if v["step"] == step - end), None)
            if at is not None and at["t"] - self._lap_start_t >= cfg.min_lap_time_s:
                self._stretch_best = {**at, "peak": score, "seen": step}
            return None
        if best is None or not (
            score <= best["peak"] - _STRETCH_FALL
            or (step - best["seen"]) * _STRETCH_STEP_M >= _STRETCH_PAST_M
        ):
            return None
        self._stretch_best = None
        self._window = {
            "peak": best["peak"],
            "t": best["t"],
            "dist": best["dist"],
            "yaw": best["yaw"],
            "sig": best["sig"],
            "ref": REFERENCE_DRIVING,
        }
        return self._close_window()

    def lap_length_m(self) -> float | None:
        """The lap length the window scales with: the median odometry distance of the last
        `_LAP_LENGTH_LAPS` laps the camera counted (an odometry-anchored lap is not a measurement
        and is left out), None before lap 1 closes or without driving_reference."""
        recent = self._lap_distances[-_LAP_LENGTH_LAPS:]
        if not self.cfg.driving_reference or not recent:
            return None
        return sorted(recent)[len(recent) // 2]

    def distance_gate_m(self) -> float:
        """Path length a lap must reach before a window may open (from lap 2 with
        driving_reference: `lap_gate_ratio` times the lap length)."""
        length = self.lap_length_m()
        return self.cfg.min_lap_distance_m if length is None else self.cfg.lap_gate_ratio * length

    def window_close_m(self) -> float | None:
        """Path length at which the window of this lap closes (None outside window mode)."""
        length = self.lap_length_m()
        return None if length is None else self.cfg.window_close_ratio * length

    def _window_mode(self) -> bool:
        """PLAN_PNP P5: from lap 2 with driving_reference the expected-line window counts."""
        return self.cfg.driving_reference and self.lap_length_m() is not None

    def _window_step(
        self, t: float, s: float, sig: np.ndarray | None, which: str
    ) -> LapEvent | None:
        cfg = self.cfg
        length = self.lap_length_m()
        assert length is not None
        lap_dist = self.distance_m - self._lap_start_dist
        if self._expect is None and lap_dist >= length:
            self._expect = {"t": t, "dist": self.distance_m, "yaw": self.yaw_rad}
        w = self._window
        if w is None:
            if lap_dist < cfg.lap_gate_ratio * length or t - self._lap_start_t < cfg.min_lap_time_s:
                return None
            w = self._window = {"open_t": t, "n": 0, "peak": -math.inf, "index": 0}
        w["n"] += 1
        if s > w["peak"]:
            w.update(
                peak=s,
                index=w["n"],
                t=t,
                dist=self.distance_m,
                yaw=self.yaw_rad,
                sig=sig,
                ref=which,
                fell=False,
            )
        elif w["index"] > 1 and w["peak"] >= cfg.window_floor and s <= w["peak"] - cfg.peak_fall:
            w["fell"] = True
        if w.get("fell") and lap_dist >= length and abs(self.speed_mps) < _STANDING_MPS:
            return self._close_window()  # stopped past the expected line: no more views will come
        if lap_dist < cfg.window_close_ratio * length:
            return None
        # the window closes: its highest sample is the crossing if it was a real peak
        return self._close_window() if w.get("fell") else self._close_missed()

    def _close_missed(self) -> LapEvent:
        """The window closed with no counted peak: an odometry-anchored (missed) event. It is
        placed at the window's best sample when that reached `window_floor` (the line was seen but
        the peak failed a test: the window opened on its falling slope, or it had not fallen yet
        when the window closed), else where the odometry expected the line. Placing it at the
        expected line after a lap shorter than the lap length would start the next lap late, and
        its crossing would then come before the next window too (replay 2026-11-22, D v0 cw)."""
        w = self._window
        exp = self._expect
        assert w is not None and exp is not None
        self._window = None
        self._expect = None
        self.laps += 1
        self.missed_laps += 1
        self.missed_streak += 1
        peak = w["peak"] if math.isfinite(w["peak"]) else 0.0
        at = (
            {"t": w["t"], "dist": w["dist"], "yaw": w["yaw"]}
            if peak >= self.cfg.window_floor
            else exp
        )
        lap_time = at["t"] - self._lap_start_t
        event = LapEvent(
            lap=self.laps,
            lap_time_s=lap_time,
            # lap 1 is always a camera lap, so a best exists; an anchored lap never sets it
            best_lap_s=self.best_lap_s if self.best_lap_s is not None else lap_time,
            peak_similarity=peak,
            crossing_time_s=at["t"],
            distance_m=at["dist"] - self._lap_start_dist,
            heading_turns=(at["yaw"] - self._lap_start_yaw) / _TWO_PI if self.yaw_seen else None,
            reference=w.get("ref", REFERENCE_STANDING),
            anchor=ANCHOR_ODOMETRY,
        )
        self._lap_start_t = at["t"]
        self._lap_start_dist = at["dist"]
        self._lap_start_yaw = at["yaw"]
        return event

    def _close_window(self) -> LapEvent:
        w = self._window
        assert w is not None
        self._window = None
        self._expect = None
        self._armed = False
        self._suppressed = False
        self.laps += 1
        self.missed_streak = 0
        lap_time = w["t"] - self._lap_start_t
        self.last_lap_s = lap_time
        self.best_lap_s = lap_time if self.best_lap_s is None else min(self.best_lap_s, lap_time)
        event = LapEvent(
            lap=self.laps,
            lap_time_s=lap_time,
            best_lap_s=self.best_lap_s,
            peak_similarity=w["peak"],
            crossing_time_s=w["t"],
            distance_m=w["dist"] - self._lap_start_dist,
            heading_turns=(w["yaw"] - self._lap_start_yaw) / _TWO_PI if self.yaw_seen else None,
            reference=w["ref"] if self.cfg.driving_reference else None,
            anchor=ANCHOR_CAMERA if self.cfg.driving_reference else None,
        )
        if self.cfg.driving_reference:
            self._lap_distances.append(event.distance_m)
            if self._drive_ref is None and w["sig"] is not None:
                self._drive_ref = w["sig"]  # the peak frame of lap 1
        self._lap_start_t = w["t"]
        self._lap_start_dist = w["dist"]
        self._lap_start_yaw = w["yaw"]
        return event

    # ------------------------------------------------------------------ reporting

    def freshness(self, now: float) -> dict[str, Any]:
        """What this counter knows about its own inputs at clock time `now` (JSON-able): the image
        sequence number (advances only with processed frames), the age of the last frame, whether
        the camera is fresh (a frame within `frame_stale_s`), the same for the wheel odometry, and
        the number of resets served. `/lap/status` repeats `running` and a similarity on a timer
        whether or not images arrive; these keys are what tells a live camera from a dead one."""
        limit = self.cfg.frame_stale_s
        frame_age = None if self.last_frame_t is None else max(0.0, now - self.last_frame_t)
        odom_age = None if self._last_odom_t is None else max(0.0, now - self._last_odom_t)
        fresh = frame_age is not None and frame_age <= limit
        return {
            "camera": "no_frames" if frame_age is None else ("fresh" if fresh else "stale"),
            "camera_fresh": fresh,
            "frame_seq": self.frame_seq,
            "frame_age_s": frame_age,
            "frames_since_reset": self.frames_since_reset,
            "reset_id": self.reset_id,
            "odom_age_s": odom_age,
            "odom_fresh": odom_age is not None and odom_age <= limit,
        }

    def status(self) -> dict[str, Any]:
        """JSON-able snapshot for /lap/status."""
        out = {
            "state": self.state,
            "similarity": self.similarity,
            "laps": self.laps,
            "last_lap_s": self.last_lap_s,
            "best_lap_s": self.best_lap_s,
            "armed": self._armed,
            "speed_mps": self.speed_mps,
            "distance_m": self.distance_m - self._lap_start_dist
            if self.state == STATE_RUNNING
            else 0.0,
            "heading_turns": (self.yaw_rad - self._lap_start_yaw) / _TWO_PI
            if self.yaw_seen and self.state == STATE_RUNNING
            else None,
            "odom_seen": self.odom_seen,
        }
        if self.cfg.driving_reference:
            out["driving_reference"] = self._drive_ref is not None
            out["lap_gate_m"] = self.distance_gate_m()
            out["window_close_m"] = self.window_close_m()
            out["window_open"] = self._window is not None and self._window_mode()
            out["missed_streak"] = self.missed_streak
            out["missed_laps"] = self.missed_laps
        if self.cfg.start_stretch:
            out["stretch_similarity"] = self.stretch_similarity
        return out
