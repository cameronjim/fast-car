"""Real-bag stages of the second dynamics iteration (`iter2_roles.py`, `iter2_rule.py`).

    uv run --group train python -m racer_pnp_dynamics.stages_iter2 split      # then commit it
    uv run --group train python -m racer_pnp_dynamics.stages_iter2 truth      # T2 of session 3
    uv run --group train python -m racer_pnp_dynamics.stages_iter2 fit --version v0.11
    uv run --group train python -m racer_pnp_dynamics.stages_iter2 fit-summary --version v0.11
    uv run --group train python -m racer_pnp_dynamics.stages_iter2 bench-bundles --version v0.11
    uv run --group train python -m racer_pnp_dynamics.stages_iter2 h3-eval --version v0.11 --freeze-sha <sha>

Exploration uses `stages_iter explore --data pnp2` (validation only). `truth` computes the T2
motion of every session 3 part (no model is run). `h3-eval` is the one pass of a version: it needs
the split, the version's rule file, fit summary and solve file committed, HEAD equal to
`--freeze-sha` and a clean checkout.
"""

from __future__ import annotations

import datetime as dt
import json
import logging
import pickle
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import iter2_roles, iter2_rule, proto
from .stages_iter import (
    DATA_ROOT,
    DEVICE_NOTE,
    SOLVE_FILE,
    V01,
    V07P,
    V07P_ID,
    IterContext,
    cache_dir,
    pointer_dir,
    replace_args,
    train_configs,
)

LOG = logging.getLogger(__name__)
RULE_DIR = Path("evaluation") / "prereg" / "dyn-iter"
V_MAX_MPS = 1.3


@dataclass(frozen=True)
class Version2:
    key: str
    model_id: str
    configs: tuple[str, ...]
    # configs whose solve item (0.6 x dyn-v0.7p, fast_mlp + float32) was met before the fit
    allowed_configs: tuple[str, ...]
    seeds: tuple[int, ...] = (0, 1, 2)
    data: str = "pnp2"


VERSIONS: dict[str, Version2] = {
    # dyn-v0.11: the ground scale residual at width 8 and 16, with and without a yaw weighted loss,
    # on the PnP sessions plus session 2 and session 3's train and validation parts
    "v0.11": Version2(
        "v0.11",
        "dyn-v0.11-2026-12-01",
        (
            "multi_step_from_one_capped_wd1e-2_gs_h8",
            "multi_step_from_one_capped_wd1e-2_gs_h16",
            "multi_step_from_one_capped_wd1e-2_gs_yaw2_h8",
            "multi_step_from_one_capped_wd1e-2_gs_yaw2_h16",
            "multi_step_from_one_capped_wd1e-2_gs_yaw3_h8",
        ),
        # width bench before the fit (bench-widths, fast_mlp + float32, ros-dev:ci arm64): width 8
        # 0.62 x dyn-v0.7p, width 16 0.76 x, so no width meets 0.60; the width 8 configs (the
        # nearest) are the ones shipping may come from, width 16 is frontier only
        allowed_configs=(
            "multi_step_from_one_capped_wd1e-2_gs_h8",
            "multi_step_from_one_capped_wd1e-2_gs_yaw2_h8",
            "multi_step_from_one_capped_wd1e-2_gs_yaw3_h8",
        ),
        seeds=(0, 1),
    ),
}


def version(key: str, args=None) -> Version2:
    if key not in VERSIONS:
        raise SystemExit(f"unknown version {key!r}; known {sorted(VERSIONS)}")
    v = VERSIONS[key]
    if args is not None:
        args.data = v.data
    return v


def rule_relative(model_id: str) -> Path:
    return RULE_DIR / f"{model_id}.yaml"


def _fit_pkl(args, v: Version2) -> Path:
    return cache_dir(args) / f"{v.model_id}-fit.pkl"


def load_fit(args, v: Version2) -> dict:  # pragma: no cover - real data
    return pickle.loads(_fit_pkl(args, v).read_bytes())


def residual_of(fit: dict, config: str, seed: int):
    for c in fit["candidates"]:
        if c.config.name == config and c.seed == seed:
            return c.residual
    raise KeyError((config, seed))


def hidden_of(fit: dict, config: str) -> int:
    for c in fit["candidates"]:
        if c.config.name == config:
            return int(c.config.hidden)
    raise KeyError(config)


def split_cmd(args) -> int:  # pragma: no cover - real data
    from .vehicle import repo_root

    path = args.cache / f"{iter2_roles.SESSION3_BAG}.runs-v05.json"
    doc = json.loads(path.read_text())
    parts = iter2_roles.plan_parts(iter2_roles.SESSION3_BAG, doc["runs"])
    iter2_roles.check_parts(parts)
    out = repo_root() / iter2_roles.SPLIT_FILE
    out.write_text(
        iter2_roles.split_document(parts, float(doc["first_scan_log_time_s"])), encoding="utf-8"
    )
    for role in iter2_roles.ROLES:
        s = sum(p.duration_s for p in parts if p.role == role)
        LOG.info("%s: %d parts, %.1f s", role, sum(p.role == role for p in parts), s)
    return 0


def truth_cmd(args) -> int:  # pragma: no cover - real data
    """T2 of every session 3 part (train, validation and H3). Runs no model."""
    from . import stages_proto
    from .stages_iter import load_s3_parts
    from .vehicle import load_vehicle, repo_root

    parts = load_s3_parts(repo_root())
    a = replace_args(args, truth_only=True)
    stages_proto.bag_segments(a, parts, iter2_roles.ROLES, load_vehicle())
    return 0


def val_metrics(ctx, residual) -> dict[str, float]:  # pragma: no cover - real data
    from .ground_motion import contract1_window_errors
    from .scoring_v05 import macro_at
    from .strata import assign_strata

    strata = assign_strata(ctx.val.direction, ctx.val.start_speed)
    e = contract1_window_errors(ctx.val, ctx.v01, ctx.fvehicle, residual, (1.0,))[1.0]
    return macro_at(e, strata)


def fit_cmd(args) -> int:  # pragma: no cover - real data
    v = version(args.version, args)
    if not v.allowed_configs:
        raise SystemExit(f"{v.key}: allowed_configs is empty (run the width bench first)")
    ctx = IterContext(args)
    cands = train_configs(ctx, v.configs, v.seeds, args)
    val = {(c.config.name, c.seed): val_metrics(ctx, c.residual) for c in cands}
    ref = val_metrics(ctx, ctx.v07p)
    ship, frontier, table = iter2_rule.select(val, ref, v.allowed_configs)
    fit = {
        "version": v.key,
        "candidates": cands,
        "shipping_config": ship[0],
        "shipping_seed": ship[1],
        "shipping_hidden": hidden_of({"candidates": cands}, ship[0]),
        "frontier": frontier,
        "selection_table": table,
        "val": {f"{k[0]} s{k[1]}": m for k, m in val.items()},
        "val_ref": {V07P: ref, V01: val_metrics(ctx, None)},
        "val_windows": len(ctx.val),
        "train_segments": len(ctx.train),
        "train_s": float(sum((s.i1 - s.i0) for s in ctx.train if s.split == proto.TRAIN)) * 0.05,
    }
    _fit_pkl(args, v).write_bytes(pickle.dumps(fit))
    LOG.info("%s shipping %s seed %d", v.model_id, ship[0], ship[1])
    return 0


def fit_summary_cmd(args) -> int:  # pragma: no cover - real data
    from .stages_v06 import sha256_file
    from .vehicle import repo_root

    v = version(args.version, args)
    fit = load_fit(args, v)
    ref = fit["val_ref"][V07P]
    v01 = fit["val_ref"][V01]
    lines = [
        f"# {v.model_id} fit, frozen before its H3 pass",
        "",
        "Validation numbers only; no H3 number of any model exists when this is written.",
        "",
        (
            f"- Train segments: {fit['train_segments']} (iter2_roles: dyn-v0.7p's 2026-11-15 and "
            "2026-11-22 train and validation parts, every part of session 2, session 3's train "
            "and validation parts; no H3, H1 or H2 window)."
        ),
        f"- Validation windows: {fit['val_windows']}.",
        f"- Configs: {list(v.configs)}; seeds {list(v.seeds)}; device {DEVICE_NOTE}.",
        f"- Solve-eligible configs (width bench before the fit): {list(v.allowed_configs)}.",
        f"- Fit pickle SHA-256: {sha256_file(_fit_pkl(args, v))}.",
        "",
        (
            f"Shipping: {fit['shipping_config']} seed {fit['shipping_seed']} (hidden "
            f"{fit['shipping_hidden']}), by `iter2_rule.select`: the eligible config with the "
            "lowest mean over seeds of max(P1 ratio, Y1 ratio) to dyn-v0.7p on validation, then "
            "its seed with the lowest such ratio. Frontier: that seed of every config."
        ),
        "",
        (
            f"Validation (macro at 1.0 s): dyn-v0.7p P1 {ref['P1']:.4f} m, Y1 {ref['Y1']:.4f} rad, "
            f"C1 {ref['C1']:.4f} m; dyn-v0.1 P1 {v01['P1']:.4f}, Y1 {v01['Y1']:.4f}. dyn-v0.7p "
            "trained on session 2's train parts, so its validation numbers on session 2 flatter it."
        ),
        "",
        "| config s seed | P1 (m) | P1 ratio | Y1 (rad) | Y1 ratio | C1 ratio | S1 ratio | worst |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for name, m in sorted(fit["val"].items()):
        lines.append(
            f"| {name} | {m['P1']:.4f} | {m['P1'] / ref['P1']:.3f} | {m['Y1']:.4f} | "
            f"{m['Y1'] / ref['Y1']:.3f} | {m['C1'] / ref['C1']:.3f} | {m['S1'] / ref['S1']:.3f} | "
            f"{iter2_rule.worst_ratio(m, ref):.3f} |"
        )
    lines += ["", "| config | mean worst ratio | frontier seed |", "|---|---|---|"]
    for name, row in fit["selection_table"].items():
        lines.append(f"| {name} | {row['mean_worst_ratio']:.4f} | {fit['frontier'][name][1]} |")
    out = pointer_dir(repo_root(), v.model_id)
    out.mkdir(parents=True, exist_ok=True)
    (out / "fit-summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0


def frontier_id(v: Version2, config: str, fit: dict) -> str:
    """The model id of a frontier entry; the shipping entry keeps the version's id."""
    if config == fit["shipping_config"]:
        return v.model_id
    tag = config.replace("multi_step_from_one_capped_wd1e-2_", "")
    return f"{v.model_id}-{tag.replace('_', '-')}"


def write_bundle(args, v, fit, config, dest, git_sha, metrics, model_id):  # pragma: no cover
    from . import export
    from .stages_v06 import prereg_v06_v01, sha256_file
    from .vehicle import load_vehicle, repo_root

    root = repo_root()
    seed = fit["frontier"][config][1]
    res = residual_of(fit, config, seed)
    rule = root / rule_relative(v.model_id)
    cfg_sha = export.config_sha256(
        {
            "fit": sha256_file(_fit_pkl(args, v)),
            "rule": sha256_file(rule) if rule.is_file() else "none",
            "config": config,
            "seed": seed,
        }
    )
    data = [
        (
            f"train and validation: {V07P_ID} development split train and validation parts of "
            "2026-11-15 and 2026-11-22, every part of the 2026-11-23 session bag "
            f"{iter2_roles.SESSION2_BAG}, and the train and validation parts of the 2026-11-30 bag "
            f"{iter2_roles.SESSION3_BAG} ({iter2_roles.SPLIT_FILE.as_posix()})"
        ),
        "held out: H3 (the last 40 percent of 2026-11-30 runs 2 to 4), truth T2",
    ]
    created = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return export.write_bundle(
        dest, model_id=model_id, created_utc=created, git_sha=git_sha,
        training_config_sha256=cfg_sha, vehicle=load_vehicle(), nominal=prereg_v06_v01(root),
        residual=res, v_max_mps=V_MAX_MPS, data=data, metrics=metrics,
        golden_residual_rollouts=True,
    )  # fmt: skip


def bench_bundles_cmd(args) -> int:  # pragma: no cover - real data
    """Bench copies of every frontier entry for the solve item (written before the pass)."""
    v = version(args.version, args)
    fit = load_fit(args, v)
    for config in fit["frontier"]:
        mid = frontier_id(v, config, fit)
        dest = cache_dir(args) / "bench2" / mid
        write_bundle(args, v, fit, config, dest, "0" * 40, {"status": "bench copy"}, mid)
        LOG.info("wrote %s (%s)", dest, config)
    return 0


def check_freeze(root: Path, sha: str, v: Version2):  # pragma: no cover - real checkout
    from .stages_v06 import git, require_committed

    if git(root, "rev-parse", "HEAD") != sha:
        raise SystemExit("--freeze-sha is not the HEAD of this checkout")
    if git(root, "status", "--porcelain", "--untracked-files=no"):
        raise SystemExit("the checkout has uncommitted changes: freeze first")
    require_committed(root, rule_relative(v.model_id).as_posix())
    require_committed(root, iter2_roles.SPLIT_FILE.as_posix())
    for name in ("fit-summary.md", SOLVE_FILE):
        require_committed(root, f"training/pnp_models/{v.model_id}/{name}")


def h3_eval_cmd(args) -> int:  # pragma: no cover - real data
    """The ONE pass of a version on H3. Refits nothing; takes no option that changes a model."""
    from . import gp2, stages_proto
    from .evaluate import HORIZONS_S, eval_set
    from .ground_motion import contract1_window_errors
    from .pipeline import _json
    from .scoring_v05 import direction_macro, macro_at
    from .stages_v06 import with_measured_direction
    from .strata import assign_strata, block_bootstrap_ratio

    v = version(args.version, args)
    ctx = IterContext(args)
    root = ctx.root
    check_freeze(root, args.freeze_sha, v)
    rule = iter2_rule.parse_rule((root / rule_relative(v.model_id)).read_bytes())
    fit = load_fit(args, v)
    solve = json.loads((pointer_dir(root, v.model_id) / SOLVE_FILE).read_text())
    ship = fit["shipping_config"]
    models = {V01: None, V07P: ctx.v07p}
    for config, (_, seed) in fit["frontier"].items():
        models[config] = residual_of(fit, config, seed)
    LOG.info("freeze %s; reading H3", args.freeze_sha)
    h3_parts = [p for p in ctx.s3_parts if p.role == iter2_roles.H3]
    segs = stages_proto.bag_segments(
        replace_args(args, truth_only=False), h3_parts, (iter2_roles.H3,), ctx.vehicle
    )
    segs = [s for s in segs if s.run.has_odom]
    es = with_measured_direction(eval_set(segs), segs)
    strata = assign_strata(es.direction, es.start_speed)
    errs = {
        n: contract1_window_errors(es, ctx.v01, ctx.fvehicle, r, HORIZONS_S)
        for n, r in models.items()
    }
    macro = {n: macro_at(e[1.0], strata) for n, e in errs.items()}
    dirs = sorted(set(es.direction.tolist()))
    per_dir = {n: {d: direction_macro(e[1.0], strata, d) for d in dirs} for n, e in errs.items()}
    boot = {
        n: {
            f: block_bootstrap_ratio(errs[n][1.0][f], errs[V07P][1.0][f], strata, es.block)
            for f in ("pos", "yaw")
        }
        for n in fit["frontier"]
    }
    sweep = gp2.stability_sweep(
        ctx.v01, models[ship], ctx.vehicle, V_MAX_MPS, samples=int(rule.gate["sweep_samples"])
    )
    ratios = solve["ratio_fast_f32"]
    outcome, items = iter2_rule.decide(
        rule, len(es), macro[V07P], macro[ship], float(ratios[ship]), sweep.passed, sweep.samples
    )
    out = {
        "version": v.key,
        "model_id": v.model_id,
        "freeze_sha": args.freeze_sha,
        "rule_sha256": rule.sha256,
        "outcome": outcome,
        "items": [i.__dict__ for i in items],
        "shipping": {
            "config": ship,
            "seed": fit["shipping_seed"],
            "hidden": fit["shipping_hidden"],
        },
        "windows": len(es),
        "direction_windows": {d: int(np.sum(es.direction == d)) for d in dirs},
        "strata": dict(strata.counts),
        "macro_1s": macro,
        "per_direction_1s": per_dir,
        "bootstrap_vs_v07p": boot,
        "solve": solve,
        "sweep": sweep.to_dict(),
        "frontier": {c: list(s) for c, s in fit["frontier"].items()},
    }
    folder = pointer_dir(root, v.model_id)
    (folder / "pass-result.json").write_text(json.dumps(_json(out), indent=2, default=str))
    report = render_report(out, fit)
    (folder / "pass-report.md").write_text(report, encoding="utf-8")
    dest_root = args.models.parent / "models-candidate"  # never the default folder (decision 45)
    ref = macro[V07P]
    mm = {
        "rule": outcome,
        "P1_ratio_vs_v07p_H3": macro[ship]["P1"] / ref["P1"],
        "Y1_ratio_vs_v07p_H3": macro[ship]["Y1"] / ref["Y1"],
        "C1_ratio_vs_v07p_H3": macro[ship]["C1"] / ref["C1"],
        "solve_ratio_vs_v07p_fast_f32": float(ratios[ship]),
    }
    bundle = dest_root / v.model_id
    write_bundle(args, v, fit, ship, bundle, args.freeze_sha, _json(mm), v.model_id)
    import shutil

    shutil.copy(bundle / "manifest.yaml", folder / "manifest.yaml")
    (folder / "metrics.json").write_text(json.dumps(_json(mm), indent=2), encoding="utf-8")
    print(report)
    return 0


def render_report(out: dict, fit: dict) -> str:
    ref = out["macro_1s"][V07P]
    lines = [
        f"# {out['model_id']} pass on H3: {out['outcome']}",
        "",
        f"Freeze commit `{out['freeze_sha']}`; rule SHA-256 {out['rule_sha256']}.",
        "",
        (
            f"H3: the last 40 percent of 2026-11-30 runs 2 to 4, {out['windows']} windows "
            f"(per direction {out['direction_windows']}; strata {out['strata']})."
        ),
        "",
        (
            f"Shipping (decides): {out['shipping']['config']} seed {out['shipping']['seed']} "
            f"(hidden {out['shipping']['hidden']})."
        ),
        "",
        "| item | value | limit | pass |",
        "|---|---|---|---|",
    ]
    for i in out["items"]:
        lines.append(f"| {i['name']} | {i['value']:.4f} | {i['limit']:g} | {i['passed']} |")
    lines += [
        "",
        (
            "All models at 1.0 s (macro over strata); ratios to dyn-v0.7p. Frontier rows are "
            "reported only (one pass, chosen on validation; a pick among them after this table "
            "is post hoc)."
        ),
        "",
        "| model | P1 m | P1 ratio | Y1 rad | Y1 ratio | C1 m | C1 ratio | S1 ratio | solve ratio | P1 boot | Y1 boot |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    ratios = out["solve"]["ratio_fast_f32"]
    for n, m in out["macro_1s"].items():
        b = out["bootstrap_vs_v07p"].get(n)
        pb = f"{b['pos']['lo']:.3f}-{b['pos']['hi']:.3f}" if b else ""
        yb = f"{b['yaw']['lo']:.3f}-{b['yaw']['hi']:.3f}" if b else ""
        sr = ratios.get(n, "")
        sr = f"{sr:.3f}" if isinstance(sr, float) else str(sr)
        lines.append(
            f"| {n} | {m['P1']:.4f} | {m['P1'] / ref['P1']:.3f} | {m['Y1']:.4f} | "
            f"{m['Y1'] / ref['Y1']:.3f} | {m['C1']:.4f} | {m['C1'] / ref['C1']:.3f} | "
            f"{m['S1'] / ref['S1']:.3f} | {sr} | {pb} | {yb} |"
        )
    lines += ["", "Per direction (P1 m / Y1 rad):", ""]
    for n, dd in out["per_direction_1s"].items():
        lines.append(
            f"- {n}: " + "; ".join(f"{d} {v['P1']:.4f} / {v['Y1']:.4f}" for d, v in dd.items())
        )
    return "\n".join(lines) + "\n"


STAGE_COMMANDS = {
    "split": split_cmd,
    "truth": truth_cmd,
    "fit": fit_cmd,
    "fit-summary": fit_summary_cmd,
    "bench-bundles": bench_bundles_cmd,
    "h3-eval": h3_eval_cmd,
}


def main(argv: list[str]) -> int:  # pragma: no cover - real data
    import argparse

    parser = argparse.ArgumentParser(prog="racer_pnp_dynamics.stages_iter2")
    parser.add_argument("command", choices=tuple(STAGE_COMMANDS))
    parser.add_argument("--version", default="v0.11")
    parser.add_argument("--bags", type=Path, default=DATA_ROOT / "bags")
    parser.add_argument("--models", type=Path, default=DATA_ROOT / "pnp" / "models")
    parser.add_argument("--cache", type=Path, default=DATA_ROOT / "pnp" / "cache")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--freeze-sha", default=None)
    args = parser.parse_args(argv)
    args.data = "pnp2"
    logging.basicConfig(level=logging.INFO)
    return STAGE_COMMANDS[args.command](args)


if __name__ == "__main__":  # pragma: no cover
    import sys

    raise SystemExit(main(sys.argv[1:]))
