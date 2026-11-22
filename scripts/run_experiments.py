"""Experiment runner: BASE vs DIST vs RES under matched conditions.

For every combination of map setting, robot count n, group size k and seed,
the runner builds one instance and one initial plan P0, then runs each variant
on it with the same seed and the same time budget. Every final plan is checked
by the independent validator. One CSV row is written per run.

The column ``lower_bound`` is the sum of the robots' shortest distances with
the other robots ignored. Final cost divided by it is the quality measure that
papers report (1.0 = optimal).

The column ``initial_method`` says how P0 was built (see ``--initial``). To
compare different robot counts fairly, use one method for all of them, for
example ``--initial pibt``.

BASE and DIST do not use CERTIFY, so they run once per instance and k. RES
runs once per CERTIFY search limit.

Examples
--------
Choose k and the CERTIFY limit on two-room maps:

    python3 scripts/run_experiments.py --map bottleneck --widths 1 2 3 \
        --agents 16 24 --k 2 4 8 --certify-limit 500 2000 8000 \
        --time 5 --seeds 5 --out results/tuning.csv

A Moving AI benchmark map:

    python3 scripts/run_experiments.py --map movingai \
        --map-file maps/random-32-32-20.map --scen-file 'maps/random-32-32-20-random-{i}.scen' \
        --agents 20 40 60 --k 4 --time 10 --seeds 5 --out results/random32.csv

"{i}" in --scen-file is replaced by the seed number plus one, so every seed
uses a different scenario file (the benchmark has files 1 to 25 per map).
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mapf_lns import Mode, initial_plan, is_valid, run_lns  # noqa: E402
from mapf_lns.experiments import make_grid, make_instance  # noqa: E402


def cost_at(trace: list[tuple[float, int]], t: float) -> int:
    """Total cost of the plan held at time ``t`` (trace is sorted by time)."""
    cost = trace[0][1]
    for when, c in trace:
        if when > t:
            break
        cost = c
    return cost


def lower_bound(inst) -> int:
    """Sum over robots of the shortest distance from start to goal, other robots ignored.

    No valid plan can cost less. Papers report cost divided by this bound.
    """
    return sum(int(inst.grid.bfs_distances(g)[s]) for s, g in zip(inst.starts, inst.goals))


def map_settings(args) -> list[tuple[str, str, dict, dict]]:
    """Return (map label, congestion value, grid spec, placement options)."""
    if args.map == "bottleneck":
        return [
            (
                f"bottleneck-{args.room_w}x{args.room_h}-len{args.corridor_len}", str(w),
                dict(kind="bottleneck", room_w=args.room_w, room_h=args.room_h,
                     corridor_len=args.corridor_len, corridor_width=w),
                dict(placement="sides", room_w=args.room_w),
            )
            for w in args.widths
        ]
    if args.map == "random":
        return [
            (
                f"random-{args.size[0]}x{args.size[1]}", str(p),
                dict(kind="random", width=args.size[0], height=args.size[1],
                     obstacle_prob=p, map_seed=args.map_seed),
                dict(placement=args.placement or "random"),
            )
            for p in args.obstacles
        ]
    if not args.map_file or not args.scen_file:
        raise SystemExit("--map movingai needs --map-file and --scen-file")
    return [(
        Path(args.map_file).stem, "",
        dict(kind="movingai", map_file=args.map_file),
        dict(placement="scenario", scen_file=args.scen_file),
    )]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--map", choices=["bottleneck", "random", "movingai"], default="bottleneck")
    ap.add_argument("--room-w", type=int, default=6)
    ap.add_argument("--room-h", type=int, default=7)
    ap.add_argument("--corridor-len", type=int, default=6)
    ap.add_argument("--widths", type=int, nargs="+", default=[1, 3],
                    help="corridor widths (bottleneck maps); smaller = more congestion")
    ap.add_argument("--size", type=int, nargs=2, default=[16, 16], metavar=("W", "H"))
    ap.add_argument("--obstacles", type=float, nargs="+", default=[0.1],
                    help="obstacle probabilities (random maps)")
    ap.add_argument("--map-seed", type=int, default=0)
    ap.add_argument("--placement", choices=["sides", "random"], default=None)
    ap.add_argument("--map-file")
    ap.add_argument("--scen-file")
    ap.add_argument("--agents", type=int, nargs="+", default=[8, 16, 24])
    ap.add_argument("--k", type=int, nargs="+", default=[4], help="group sizes")
    ap.add_argument("--certify-limit", type=int, nargs="+", default=[2000],
                    help="CERTIFY expansion limits (RES only)")
    ap.add_argument("--modes", nargs="+", default=[m.value for m in Mode],
                    choices=[m.value for m in Mode])
    ap.add_argument("--time", type=float, default=2.0, help="seconds per run")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--checkpoints", type=int, default=4,
                    help="record the cost at this many evenly spaced times")
    ap.add_argument("--horizon", type=int, default=None)
    ap.add_argument("--initial", choices=["auto", "pp", "pibt"], default="auto",
                    help="first plan: pp = prioritized planning (short routes, fails on crowded "
                         "maps), pibt = PIBT (works on crowded maps, longer routes), "
                         "auto = pp, then pibt if pp fails")
    ap.add_argument("--out", type=Path, default=Path("results/experiment.csv"))
    args = ap.parse_args()

    fractions = [(j + 1) / args.checkpoints for j in range(args.checkpoints)]
    cost_cols = [f"cost_at_{round(100 * f)}pct" for f in fractions]
    fields = [
        "map", "congestion", "n", "k", "certify_limit", "seed", "mode", "time_budget",
        "initial_method", "initial", "final", *cost_cols, "attempts", "dist_skips", "certify_rejects",
        "certify_unknown", "repairs_run", "repairs_failed", "repairs_not_better", "accepted",
        "exp_certify", "exp_repair", "t_certify", "t_repair", "t_total", "lower_bound",
    ]
    rows: list[dict] = []
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for label, congestion, spec, place in map_settings(args):
            grid = make_grid(spec)
            for n in args.agents:
                for seed in range(args.seeds):
                    try:
                        opts = dict(place)
                        if opts.get("scen_file"):
                            # "{i}" in the path picks a different scenario file per seed.
                            opts["scen_file"] = opts["scen_file"].replace("{i}", str(seed + 1))
                        inst = make_instance(grid, n, seed, horizon=args.horizon, **opts)
                    except (ValueError, OSError) as exc:
                        print(f"{label} {congestion} n={n} seed={seed}: skipped ({exc})")
                        continue
                    first = initial_plan(inst, seed, args.initial)
                    if first is None:
                        print(f"{label} {congestion} n={n} seed={seed}: no initial plan, skipped")
                        continue
                    p0, method = first
                    bound = lower_bound(inst)
                    for k in args.k:
                        if k > n:
                            continue
                        for mode in args.modes:
                            limits = args.certify_limit if mode == "RES" else [None]
                            for limit in limits:
                                plan, s = run_lns(
                                    inst, p0, mode=mode, group_size=k, max_attempts=10**12,
                                    time_limit=args.time, certify_expansion_limit=limit,
                                    seed=seed,
                                )
                                if not is_valid(inst, plan):
                                    raise AssertionError("final plan failed validation")
                                row = dict(
                                    map=label, congestion=congestion, n=n, k=k,
                                    certify_limit="" if limit is None else limit,
                                    seed=seed, mode=mode, time_budget=args.time,
                                    initial_method=method,
                                    initial=s.initial_cost, final=s.final_cost,
                                    attempts=s.attempts, dist_skips=s.dist_skips,
                                    certify_rejects=s.certify_rejects,
                                    certify_unknown=s.certify_unknown,
                                    repairs_run=s.repairs_run, repairs_failed=s.repairs_failed,
                                    repairs_not_better=s.repairs_not_better,
                                    accepted=s.accepted, exp_certify=s.expansions_certify,
                                    exp_repair=s.expansions_repair,
                                    t_certify=round(s.time_certify, 4),
                                    t_repair=round(s.time_repair, 4),
                                    t_total=round(s.time_total, 4),
                                    lower_bound=bound,
                                )
                                for col, frac in zip(cost_cols, fractions):
                                    row[col] = cost_at(s.cost_trace, frac * args.time)
                                writer.writerow(row)
                                f.flush()
                                rows.append(row)
                    print(f"done: {label} {congestion} n={n} seed={seed} (first plan: {method})",
                          flush=True)

    if not rows:
        print("no runs completed")
        return
    print(f"\n{len(rows)} runs written to {args.out}\n")
    print(f"{'congestion':>10} {'n':>4} {'k':>3} {'mode':>4} {'limit':>6} {'runs':>4} "
          f"{'P0':>8} {'final':>8} {'gain%':>6} {'attempts':>9} {'skip%':>6} {'accepted':>8}")
    order = {m.value: j for j, m in enumerate(Mode)}
    key = lambda r: (r["map"], r["congestion"], r["n"], r["k"], order[r["mode"]],  # noqa: E731
                     r["certify_limit"] or 0)
    groups: dict[tuple, list[dict]] = {}
    for r in sorted(rows, key=key):
        groups.setdefault(key(r), []).append(r)
    for grp in groups.values():
        r0 = grp[0]
        mean = lambda col: statistics.mean(r[col] for r in grp)  # noqa: E731
        attempts = sum(r["attempts"] for r in grp)
        skipped = sum(r["dist_skips"] + r["certify_rejects"] for r in grp)
        gain = 100 * (mean("initial") - mean("final")) / mean("initial")
        print(f"{r0['congestion']:>10} {r0['n']:>4} {r0['k']:>3} {r0['mode']:>4} "
              f"{str(r0['certify_limit']):>6} {len(grp):>4} {mean('initial'):>8.1f} "
              f"{mean('final'):>8.1f} {gain:>6.2f} {mean('attempts'):>9.0f} "
              f"{100 * skipped / max(attempts, 1):>5.1f}% {mean('accepted'):>8.1f}")


if __name__ == "__main__":
    main()
