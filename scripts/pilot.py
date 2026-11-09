"""Diagnostic pilot: BASE vs DIST vs RES on a two-room bottleneck map.

This is a smoke test that the whole pipeline runs end to end with matched
initial plans, seeds, and time budgets. It is NOT the final experiment.

    python3 scripts/pilot.py --time 2 --seeds 3
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mapf_lns import Instance, Mode, is_valid, prioritized_initial_plan, run_lns  # noqa: E402
from mapf_lns.generators import bottleneck_grid, side_to_side  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--agents", type=int, nargs="+", default=[8, 16, 24])
    ap.add_argument("--widths", type=int, nargs="+", default=[1, 3])
    ap.add_argument("--k", type=int, default=4)
    ap.add_argument("--time", type=float, default=2.0, help="seconds per run")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--certify-limit", type=int, default=2000)
    ap.add_argument("--csv", type=Path, default=None)
    args = ap.parse_args()

    rows = []
    for width in args.widths:
        grid = bottleneck_grid(room_w=6, room_h=7, corridor_len=6, corridor_width=width)
        H = 4 * (grid.width + grid.height)
        for n in args.agents:
            for seed in range(args.seeds):
                starts, goals = side_to_side(grid, n, seed, room_w=6)
                inst = Instance(grid, starts, goals, H)
                p0 = prioritized_initial_plan(inst, seed)
                if p0 is None:
                    print(f"width={width} n={n} seed={seed}: no initial plan, skipped")
                    continue
                for mode in Mode:
                    plan, s = run_lns(
                        inst, p0, mode=mode, group_size=min(args.k, n),
                        max_attempts=10**9, time_limit=args.time,
                        certify_expansion_limit=args.certify_limit, seed=seed,
                    )
                    assert is_valid(inst, plan)
                    rows.append(dict(
                        width=width, n=n, seed=seed, mode=mode.value,
                        initial=s.initial_cost, final=s.final_cost,
                        attempts=s.attempts, dist_skips=s.dist_skips,
                        certify_rejects=s.certify_rejects, certify_unknown=s.certify_unknown,
                        repairs=s.repairs_run, accepted=s.accepted,
                        exp_certify=s.expansions_certify, exp_repair=s.expansions_repair,
                        t_certify=round(s.time_certify, 3), t_repair=round(s.time_repair, 3),
                    ))

    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    print(f"{'width':>5} {'n':>3} {'mode':>4} {'P0':>6} {'final':>6} {'attempts':>8} "
          f"{'skip%':>6} {'repairs':>7} {'acc':>4}")
    keys = sorted({(r["width"], r["n"], r["mode"]) for r in rows},
                  key=lambda k: (k[0], k[1], list(Mode).index(Mode(k[2]))))
    for width, n, mode in keys:
        grp = [r for r in rows if (r["width"], r["n"], r["mode"]) == (width, n, mode)]
        mean = lambda f: statistics.mean(r[f] for r in grp)  # noqa: E731
        skipped = sum(r["dist_skips"] + r["certify_rejects"] for r in grp)
        attempts = sum(r["attempts"] for r in grp)
        print(f"{width:>5} {n:>3} {mode:>4} {mean('initial'):>6.1f} {mean('final'):>6.1f} "
              f"{mean('attempts'):>8.0f} {100 * skipped / attempts:>5.1f}% "
              f"{mean('repairs'):>7.0f} {mean('accepted'):>4.1f}")


if __name__ == "__main__":
    main()
