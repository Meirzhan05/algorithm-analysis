#!/usr/bin/env python3
"""Analyse MAPF-LNS experiment results: does screening lower the cost within a fixed time budget?

Usage
-----
    python3 scripts/analyze.py results/main/*.csv --out results/analysis

The script accepts one or more CSV files written by ``scripts/run_experiments.py`` and
concatenates them.  It needs only the Python standard library.  Figures are written only if
matplotlib can be imported (nothing is ever installed; if matplotlib is missing, figures are
skipped and a note is printed).  Optional flags: ``--boot N`` (bootstrap resamples, default
2000) and ``--seed N`` (bootstrap random seed, default 12345).

Variants
--------
Each run belongs to one variant: BASE (no screening), DIST, or RES.  RES can appear with
several ``certify_limit`` values; every (RES, limit) pair is its own variant, shown as
``RES(2000)`` and so on.  All variants of one instance start from the same first plan.

Pairing and sign convention
---------------------------
One *instance* is (map, congestion, n, seed).  A paired comparison matches the run of a
variant with the BASE run on the same instance and the same group size k.  The paired
difference is

    difference = cost(BASE) - cost(variant)

Lower cost is better, so a POSITIVE difference means the variant is better than BASE.  A
"win" is a pair with difference > 0, a "loss" has difference < 0, and a "tie" is 0.

Statistics (all standard library)
---------------------------------
* Bootstrap 95% confidence interval for the mean paired difference: percentile method,
  resampling pairs with replacement, with a fixed random seed.
* Exact two-sided sign test: ties are dropped, then p = min(1, 2 * P(X <= min(wins, losses)))
  for X ~ Binomial(wins + losses, 1/2).
* Pooled rows (per n, per congestion, overall) pool all pairs of that group, including
  different k and seeds.  Pooling adds up raw cost differences, so instances with large
  costs weigh more; the column "mean diff, % of first plan" divides each difference by the
  cost of the first plan before averaging, which removes this scale effect.

Output files (in the --out directory)
--------------------------------------
* summary.md             all tables (per-configuration summary, paired final cost, paired
                         difference over time)
* paired_final.csv       the paired final-cost statistics in machine-readable form
* paired_over_time.csv   mean paired difference at each recorded time point
* cost_over_time_k<k>.png      (figure a) mean cost relative to the first plan against time,
                               one line per variant, rows = congestion, columns = n
* paired_diff_vs_n.png         (figure b) mean paired final-cost difference vs BASE with
                               95% CI error bars against n, one panel per congestion
  If several maps are present, figure names get the map name as a suffix.

Input notes
-----------
The time-point columns are detected from the header: every column named ``cost_at_<P>pct``.
Different files may have different sets of such columns; a pair is used at a time point
only if both runs have a value there.  A truncated last line (a file still being written)
is dropped, as is any row that cannot be parsed.  Duplicate runs (same instance, k and
variant) keep the last copy.
"""

from __future__ import annotations

import argparse
import csv
import math
import random
import re
import statistics
import sys
from collections import defaultdict
from pathlib import Path

BASE = "BASE"
COLORS = {"BASE": "#6b7780", "DIST": "#2c7fb8", "RES": "#7a4fb5"}
PCT_RE = re.compile(r"^cost_at_(\d+)pct$")
COUNT_FIELDS = ["attempts", "dist_skips", "certify_rejects", "t_certify", "t_total"]
EPS = 1e-9


# ----------------------------------------------------------------------------- loading


def variant_name(mode: str, limit: float | None) -> str:
    """Name of the variant: BASE, DIST, or RES(<limit>)."""
    if mode == "RES" and limit is not None:
        return f"RES({int(limit) if float(limit).is_integer() else limit})"
    return mode


def variant_sort_key(name: str) -> tuple:
    if name == BASE:
        return (0, 0.0)
    if name == "DIST":
        return (1, 0.0)
    m = re.match(r"RES\((.*)\)$", name)
    return (2, float(m.group(1))) if m else (2, 0.0)


def read_lines(path: Path, notes: list[str]) -> list[str]:
    """Read a CSV file as lines; drop a last line that has no newline (it may be truncated)."""
    text = path.read_text(encoding="utf-8", errors="replace")
    lines = text.split("\n")
    if lines and lines[-1] == "":
        lines.pop()  # file ended with a newline: every line is complete
    elif lines:
        dropped = lines.pop()
        notes.append(f"{path}: dropped an unfinished last line ({len(dropped)} characters)")
    return [ln for ln in lines if ln.strip()]


def to_float(text: str | None) -> float | None:
    if text is None or text.strip() == "":
        return None
    return float(text)


def load_runs(paths: list[Path]) -> tuple[dict, list[int], list[str]]:
    """Return (runs, time points, notes).

    runs maps (map, congestion, n, seed, k, variant) to a dict of numbers; the dict has
    a ``pct`` entry mapping a percent of the time budget to the cost at that time.
    """
    notes: list[str] = []
    runs: dict[tuple, dict] = {}
    all_pcts: set[int] = set()
    bad_rows = 0
    duplicates = 0
    for path in paths:
        lines = read_lines(path, notes)
        if not lines:
            notes.append(f"{path}: empty file, skipped")
            continue
        header = next(csv.reader([lines[0]]))
        pct_cols = {c: int(PCT_RE.match(c).group(1)) for c in header if PCT_RE.match(c)}
        all_pcts.update(pct_cols.values())
        width = len(header)
        for line in lines[1:]:
            fields = next(csv.reader([line]))
            if len(fields) != width:
                bad_rows += 1
                continue
            rec = dict(zip(header, fields))
            try:
                limit = to_float(rec.get("certify_limit"))
                row = {
                    "initial": float(rec["initial"]),
                    "final": float(rec["final"]),
                    "time_budget": float(rec["time_budget"]),
                    "pct": {},
                }
                for col in COUNT_FIELDS:
                    row[col] = float(rec[col])
                row["lower_bound"] = to_float(rec.get("lower_bound"))
                for col, pct in pct_cols.items():
                    value = to_float(rec[col])
                    if value is not None:
                        row["pct"][pct] = value
                key = (
                    # Benchmark maps have no congestion value; they use 0.
                    rec["map"], int(rec["congestion"] or 0), int(rec["n"]), int(rec["seed"]),
                    int(rec["k"]), variant_name(rec["mode"], limit),
                )
            except (KeyError, ValueError):
                bad_rows += 1
                continue
            if key in runs:
                duplicates += 1
            runs[key] = row
    if bad_rows:
        notes.append(f"skipped {bad_rows} rows that could not be parsed")
    if duplicates:
        notes.append(f"{duplicates} duplicate runs found; kept the last copy of each")
    return runs, sorted(all_pcts), notes


# --------------------------------------------------------------------------- statistics


def sign_test_p(wins: int, losses: int) -> float:
    """Exact two-sided sign test p-value; ties must already be dropped."""
    m = wins + losses
    if m == 0:
        return 1.0
    t = min(wins, losses)
    tail = sum(math.comb(m, i) for i in range(t + 1)) / 2 ** m
    return min(1.0, 2 * tail)


def bootstrap_ci(values: list[float], boot: int, seed: int) -> tuple[float, float]:
    """Percentile bootstrap 95% CI for the mean (fixed seed, so it is reproducible)."""
    n = len(values)
    if n < 2:
        return (math.nan, math.nan)
    rng = random.Random(seed)
    means = sorted(sum(rng.choices(values, k=n)) / n for _ in range(boot))
    lo = means[int(0.025 * boot)]
    hi = means[min(boot - 1, int(0.975 * boot))]
    return (lo, hi)


def paired_stats(pairs: list[dict], boot: int, seed: int) -> dict:
    """Statistics of the paired final-cost differences (BASE minus variant)."""
    diffs = [p["diff"] for p in pairs]
    wins = sum(d > EPS for d in diffs)
    losses = sum(d < -EPS for d in diffs)
    lo, hi = bootstrap_ci(diffs, boot, seed)
    rel = [100 * p["diff"] / p["initial"] for p in pairs if p["initial"] > 0]
    return {
        "pairs": len(diffs),
        "wins": wins,
        "ties": len(diffs) - wins - losses,
        "losses": losses,
        "mean": statistics.fmean(diffs),
        "median": statistics.median(diffs),
        "ci_lo": lo,
        "ci_hi": hi,
        "p": sign_test_p(wins, losses),
        "rel_mean": statistics.fmean(rel) if rel else math.nan,
    }


def build_pairs(runs: dict) -> tuple[list[dict], int]:
    """Pair every non-BASE run with the BASE run of the same instance and k."""
    pairs = []
    unpaired = 0
    for (map_, cong, n, seed, k, variant), row in runs.items():
        if variant == BASE:
            continue
        base = runs.get((map_, cong, n, seed, k, BASE))
        if base is None:
            unpaired += 1
            continue
        pairs.append({
            "map": map_, "congestion": cong, "n": n, "k": k, "seed": seed,
            "variant": variant,
            "initial": base["initial"],
            "diff": base["final"] - row["final"],
            "diff_at": {p: base["pct"][p] - row["pct"][p]
                        for p in row["pct"] if p in base["pct"]},
        })
    return pairs, unpaired


# ----------------------------------------------------------------------------- formatting


def f1(x: float) -> str:
    return "-" if x is None or math.isnan(x) else f"{x:.1f}"


def fs(x: float, digits: int = 1) -> str:
    """Signed number: positive values get a plus sign."""
    return "-" if x is None or math.isnan(x) else f"{x:+.{digits}f}"


def fp(p: float) -> str:
    return "<0.001" if p < 0.001 else f"{p:.3f}"


def md_table(headers: list[str], rows: list[list]) -> str:
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(c) for c in r) + " |")
    return "\n".join(out)


# ------------------------------------------------------------------------------ tables


def group_runs(runs: dict, keyfunc) -> dict:
    groups: dict = defaultdict(lambda: defaultdict(list))
    for (map_, cong, n, seed, k, variant), row in runs.items():
        groups[keyfunc(map_, cong, n, k)][variant].append(row)
    return groups


def config_summary_rows(by_variant: dict) -> list[list]:
    rows = []
    for variant in sorted(by_variant, key=variant_sort_key):
        rs = by_variant[variant]
        reduction = statistics.fmean(
            100 * (r["initial"] - r["final"]) / r["initial"] for r in rs if r["initial"] > 0)
        attempts = sum(r["attempts"] for r in rs)
        removed = sum(r["dist_skips"] + r["certify_rejects"] for r in rs)
        t_total = sum(r["t_total"] for r in rs)
        rows.append([
            variant, len(rs), f1(reduction),
            f1(statistics.fmean(r["attempts"] for r in rs)),
            f1(100 * removed / attempts) if attempts else "-",
            f1(100 * sum(r["t_certify"] for r in rs) / t_total) if t_total else "-",
            bound_ratio(rs, "initial"), bound_ratio(rs, "final"),
        ])
    return rows


def bound_ratio(rs: list[dict], col: str) -> str:
    """Mean of cost / lower bound over the runs that have a positive lower bound."""
    vals = [r[col] / r["lower_bound"] for r in rs if r.get("lower_bound")]
    return f"{statistics.fmean(vals):.3f}" if vals else "-"


def setting_label(cong: int) -> str:
    """Benchmark maps have no congestion value (stored as 0), so they get no label."""
    return f"corridor width {cong}" if cong else ""


def cell_label(key: tuple, multi_map: bool) -> str:
    map_, cong, n, k = key
    text = ", ".join(x for x in (setting_label(cong), f"n = {n}", f"k = {k}") if x)
    return f"{map_}: {text}" if multi_map else text


def paired_level_groups(pairs: list[dict]) -> list[tuple[str, dict]]:
    """Group pairs at four levels: cell (congestion, n, k), per n, per congestion, overall."""
    levels = [
        ("cell", lambda p: (p["map"], p["congestion"], p["n"], p["k"])),
        ("per n", lambda p: (p["map"], "all", p["n"], "all")),
        ("per congestion", lambda p: (p["map"], p["congestion"], "all", "all")),
        ("overall", lambda p: (p["map"], "all", "all", "all")),
    ]
    result = []
    for name, keyfunc in levels:
        groups: dict = defaultdict(list)
        for p in pairs:
            groups[(keyfunc(p), p["variant"])].append(p)
        result.append((name, groups))
    return result


def sort_group_key(item: tuple) -> tuple:
    (key, variant) = item
    sortable = tuple((0, x) if isinstance(x, int) else (1, 0) for x in key[1:])
    return (key[0], sortable, variant_sort_key(variant))


def time_mean_rows(group_pairs: list[dict], pcts: list[int]) -> tuple[int, list[str]]:
    cells = []
    for pct in pcts:
        vals = [p["diff_at"][pct] for p in group_pairs if pct in p["diff_at"]]
        cells.append(fs(statistics.fmean(vals)) if vals else "-")
    return len(group_pairs), cells


# ------------------------------------------------------------------------------ figures


def lighten(hex_color: str, amount: float) -> str:
    """Mix a colour with white; amount 0 = unchanged, 1 = white."""
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    r, g, b = (round(c + (255 - c) * amount) for c in (r, g, b))
    return f"#{r:02x}{g:02x}{b:02x}"


def variant_styles(variants: list[str]) -> dict:
    """Colour, line style and marker per variant (distinct styles as well as colours)."""
    res = [v for v in variants if v.startswith("RES")]
    res_dashes = ["-.", (0, (3, 1, 1, 1, 1, 1)), (0, (1, 1)), (0, (5, 2))]
    styles = {}
    for v in variants:
        if v == BASE:
            styles[v] = {"color": COLORS["BASE"], "linestyle": "-", "marker": "o"}
        elif v == "DIST":
            styles[v] = {"color": COLORS["DIST"], "linestyle": "--", "marker": "s"}
        else:
            i = res.index(v)
            shade = 0.0 if len(res) == 1 else 0.5 * i / (len(res) - 1)
            styles[v] = {
                "color": lighten(COLORS["RES"], shade),
                "linestyle": res_dashes[i % len(res_dashes)],
                "marker": ["^", "v", "D", "P"][i % 4],
            }
    return styles


def make_figures(runs: dict, pairs: list[dict], pcts: list[int], boot: int, seed: int,
                 out_dir: Path) -> list[str]:
    """Write the PNG figures; return a list of file names (empty if matplotlib is missing)."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not available: skipping figures (nothing was installed).")
        return []

    written: list[str] = []
    maps = sorted({key[0] for key in runs})
    variants = sorted({key[5] for key in runs}, key=variant_sort_key)
    styles = variant_styles(variants)

    for map_ in maps:
        suffix = f"_{map_}" if len(maps) > 1 else ""
        sub = {key: row for key, row in runs.items() if key[0] == map_}
        congs = sorted({key[1] for key in sub})
        ns = sorted({key[2] for key in sub})

        # (a) mean cost over time relative to the first plan, one figure per k.
        if pcts:
            for k in sorted({key[4] for key in sub}):
                fig, axes = plt.subplots(
                    len(congs), len(ns), sharex=True, sharey=True, squeeze=False,
                    figsize=(max(3.6 * len(ns) + 1.0, 6.4), 2.8 * len(congs) + 1.2))
                for r, cong in enumerate(congs):
                    for c, n in enumerate(ns):
                        ax = axes[r][c]
                        have = False
                        for v in variants:
                            ratios = defaultdict(list)
                            for key, row in sub.items():
                                if key[1:3] == (cong, n) and key[4] == k and key[5] == v \
                                        and row["initial"] > 0:
                                    for p, cost in row["pct"].items():
                                        ratios[p].append(cost / row["initial"])
                            xs = [p for p in pcts if ratios.get(p)]
                            if not xs:
                                continue
                            have = True
                            ax.plot([0] + xs, [1.0] + [statistics.fmean(ratios[p]) for p in xs],
                                    label=v, linewidth=1.6, markersize=3.5, **styles[v])
                        if not have:
                            ax.text(0.5, 0.5, "no data", ha="center", va="center",
                                    transform=ax.transAxes, color="#888888")
                        ax.set_title(", ".join(x for x in (setting_label(cong), f"n = {n}") if x),
                                     fontsize=9)
                        ax.grid(alpha=0.3)
                        if r == len(congs) - 1:
                            ax.set_xlabel("Time (% of budget)")
                        if c == 0:
                            ax.set_ylabel("Cost / first-plan cost")
                handles, labels = axes[0][0].get_legend_handles_labels()
                for row_axes in axes:
                    for ax in row_axes:
                        if ax.get_legend_handles_labels()[0]:
                            handles, labels = ax.get_legend_handles_labels()
                fig.suptitle(f"Mean cost over time relative to the first plan, k = {k}"
                             + (f"\n{map_}" if suffix else ""), fontsize=11)
                fig.legend(handles, labels, loc="lower center", ncol=len(labels), frameon=False)
                fig.tight_layout(rect=(0, 0.06, 1, 0.97))
                name = f"cost_over_time_k{k}{suffix}.png"
                fig.savefig(out_dir / name, dpi=130)
                plt.close(fig)
                written.append(name)

        # (b) mean paired final-cost difference vs BASE against n, one panel per congestion.
        sub_pairs = [p for p in pairs if p["map"] == map_]
        pvars = [v for v in variants if v != BASE and any(p["variant"] == v for p in sub_pairs)]
        if pvars:
            fig, axes = plt.subplots(1, len(congs), sharey=True, squeeze=False,
                                     figsize=(max(3.8 * len(congs) + 1.0, 6.4), 4.2))
            width = 0.12 * (min(ns[i + 1] - ns[i] for i in range(len(ns) - 1))
                            if len(ns) > 1 else ns[0])
            for c, cong in enumerate(congs):
                ax = axes[0][c]
                ax.axhline(0, color=COLORS["BASE"], linewidth=1.0)
                for j, v in enumerate(pvars):
                    xs, ys, lo, hi = [], [], [], []
                    for n in ns:
                        group = [p for p in sub_pairs
                                 if p["congestion"] == cong and p["n"] == n and p["variant"] == v]
                        if not group:
                            continue
                        st = paired_stats(group, boot, seed)
                        xs.append(n + (j - (len(pvars) - 1) / 2) * width)
                        ys.append(st["mean"])
                        lo.append(st["mean"] - st["ci_lo"] if not math.isnan(st["ci_lo"]) else 0)
                        hi.append(st["ci_hi"] - st["mean"] if not math.isnan(st["ci_hi"]) else 0)
                    if xs:
                        ax.errorbar(xs, ys, yerr=[lo, hi], label=v, capsize=3, linewidth=1.6,
                                    markersize=5, **styles[v])
                ax.set_xticks(ns)
                if setting_label(cong):
                    ax.set_title(setting_label(cong), fontsize=10)
                ax.set_xlabel("Number of robots (n)")
                ax.grid(alpha=0.3)
                if c == 0:
                    ax.set_ylabel("Mean paired difference in final cost\n"
                                  "(BASE minus variant; positive = variant better)")
            handles, labels = axes[0][0].get_legend_handles_labels()
            fig.suptitle("Final cost compared with BASE, with 95% bootstrap intervals"
                         + (f"\n{map_}" if suffix else ""), fontsize=11)
            fig.legend(handles, labels, loc="lower center", ncol=max(1, len(labels)),
                       frameon=False)
            fig.tight_layout(rect=(0, 0.08, 1, 0.97))
            name = f"paired_diff_vs_n{suffix}.png"
            fig.savefig(out_dir / name, dpi=130)
            plt.close(fig)
            written.append(name)
    return written


# -------------------------------------------------------------------------------- main


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Analyse MAPF-LNS experiment CSV files (see the module docstring).")
    ap.add_argument("csv", nargs="+", type=Path, help="one or more result CSV files")
    ap.add_argument("--out", type=Path, default=Path("results/analysis"),
                    help="output directory (default: results/analysis)")
    ap.add_argument("--boot", type=int, default=2000, help="bootstrap resamples (default 2000)")
    ap.add_argument("--seed", type=int, default=12345, help="bootstrap random seed")
    args = ap.parse_args(argv)

    paths = []
    for p in args.csv:
        if p.is_file():
            paths.append(p)
        else:
            print(f"warning: {p} is not a file, skipped", file=sys.stderr)
    if not paths:
        print("error: no input files", file=sys.stderr)
        return 1

    runs, pcts, notes = load_runs(paths)
    if not runs:
        print("error: no usable rows in the input files", file=sys.stderr)
        return 1
    args.out.mkdir(parents=True, exist_ok=True)

    maps = sorted({k[0] for k in runs})
    multi_map = len(maps) > 1
    variants = sorted({k[5] for k in runs}, key=variant_sort_key)
    budgets = sorted({r["time_budget"] for r in runs.values()})
    if len(budgets) > 1:
        notes.append("WARNING: several time budgets are mixed: "
                     + ", ".join(f"{b:g} s" for b in budgets)
                     + ". Figures and pooled rows combine them.")
    if BASE not in variants:
        notes.append("WARNING: no BASE runs found; no paired comparison is possible.")
    pairs, unpaired = build_pairs(runs)
    if unpaired:
        notes.append(f"{unpaired} non-BASE runs have no BASE run on the same instance and k "
                     "(still being written?) and are left out of the paired comparisons")
    ci_note = (f"bootstrap: {args.boot} resamples, seed {args.seed}")

    md: list[str] = []
    md.append("# MAPF-LNS screening analysis\n")
    md.append(f"Input files: {', '.join(str(p) for p in paths)}\n")
    md.append(f"Runs used: {len(runs)}. Variants: {', '.join(variants)}. "
              f"Maps: {', '.join(maps)}. "
              f"Time budget(s): {', '.join(f'{b:g} s' for b in budgets)}. "
              f"Recorded time points: {', '.join(f'{p}%' for p in pcts) or 'none'}.\n")
    md.append("**Sign convention.** Paired difference = cost(BASE) - cost(variant). "
              "Lower cost is better, so a **positive difference means the variant is better "
              "than BASE**. A win is a pair with positive difference.\n")
    md.append(f"One instance is (map, congestion, n, seed); pairs match the same instance and "
              f"the same k. Congestion is the corridor width (smaller = more congested); "
              f"benchmark maps have none. "
              f"{ci_note}.\n")
    if notes:
        md.append("**Data notes**\n")
        md.extend(f"- {n}" for n in notes)
        md.append("")

    # ---- 1. per-configuration summary
    md.append("## 1. Summary per configuration\n")
    md.append("Columns: runs; mean cost reduction from the first plan (%); mean number of repair "
              "attempts per run; share of attempts removed by screening (DIST skips plus CERTIFY "
              "rejects, as % of all attempts, summed over runs); share of total run time spent "
              "in CERTIFY (%, summed over runs); mean first-plan cost and mean final cost divided "
              "by the lower bound (sum of the robots' shortest distances with other robots "
              "ignored; 1.000 = optimal; '-' if the file has no lower_bound column).\n")
    groups = group_runs(runs, lambda m, c, n, k: (m, c, n, k))
    for key in sorted(groups):
        md.append(f"### {cell_label(key, multi_map)}\n")
        md.append(md_table(
            ["variant", "runs", "mean cost reduction %", "mean attempts",
             "attempts removed by screening %", "time in CERTIFY %",
             "first plan / lower bound", "final / lower bound"],
            config_summary_rows(groups[key])))
        md.append("")

    # ---- 1b. cost relative to the lower bound, pooled over k and seeds
    if any(r.get("lower_bound") for r in runs.values()):
        md.append("## 1b. Final cost divided by the lower bound\n")
        md.append("Mean over all runs of that row (all k and seeds). 1.000 = optimal. This is the "
                  "quality measure that MAPF papers report.\n")
        pooled = group_runs(runs, lambda m, c, n, k: (m, c, n))
        table = []
        for key in sorted(pooled):
            any_rs = [r for rs in pooled[key].values() for r in rs]
            table.append([key[0], key[1] or "-", key[2], bound_ratio(any_rs, "initial")]
                         + [bound_ratio(pooled[key].get(v, []), "final") for v in variants])
        md.append(md_table(["map", "congestion", "n", "first plan"] + variants, table))
        md.append("")

    # ---- 2. paired final cost
    md.append("## 2. Paired comparison with BASE on final cost\n")
    md.append("Difference = BASE final cost minus variant final cost (positive = variant better). "
              "W/T/L = wins / ties / losses of the variant. CI = bootstrap 95% interval of the "
              "mean difference. p = exact two-sided sign test (ties dropped). "
              "'mean diff %' is the mean difference as a percentage of the first-plan cost.\n")
    final_csv: list[list] = []
    over_time_csv: list[list] = []
    summary_levels = paired_level_groups(pairs)
    level_titles = {
        "cell": "2a. Per (congestion, n, k)",
        "per n": "2b. Pooled per n (all congestions, k and seeds)",
        "per congestion": "2c. Pooled per congestion (all n, k and seeds)",
        "overall": "2d. Pooled over everything",
    }
    headers = ["map", "congestion", "n", "k", "variant", "pairs", "W/T/L", "mean diff",
               "median diff", "95% CI of mean", "mean diff %", "sign test p"]
    stats_by_level: dict = {}
    for level, groups_l in summary_levels:
        md.append(f"### {level_titles[level]}\n")
        rows = []
        stats_by_level[level] = {}
        for item in sorted(groups_l, key=sort_group_key):
            key, variant = item
            st = paired_stats(groups_l[item], args.boot, args.seed)
            stats_by_level[level][item] = st
            map_, cong, n, k = key
            rows.append([map_, cong, n, k, variant, st["pairs"],
                         f"{st['wins']}/{st['ties']}/{st['losses']}", fs(st["mean"], 2),
                         fs(st["median"], 1), f"[{fs(st['ci_lo'], 2)}, {fs(st['ci_hi'], 2)}]",
                         fs(st["rel_mean"], 2), fp(st["p"])])
            final_csv.append([level, map_, cong, n, k, variant, st["pairs"], st["wins"],
                              st["ties"], st["losses"], st["mean"], st["median"], st["ci_lo"],
                              st["ci_hi"], st["rel_mean"], st["p"]])
        if not multi_map:
            rows = [r[1:] for r in rows]
        hdr = headers if multi_map else headers[1:]
        md.append(md_table(hdr, rows) if rows else "(no pairs)")
        md.append("")

    # ---- 3. paired difference over time
    md.append("## 3. Mean paired difference over time\n")
    md.append("Mean of (BASE cost - variant cost) at each recorded fraction of the time budget "
              "(positive = variant better). Compare the early columns with the last one to see "
              "whether screening helps early even if final costs converge. A pair counts at a "
              "time point only if both runs recorded it.\n")
    time_titles = {
        "cell": "3a. Per (congestion, n, k)",
        "per n": "3b. Pooled per n",
        "per congestion": "3c. Pooled per congestion",
        "overall": "3d. Pooled over everything",
    }
    th = ["map", "congestion", "n", "k", "variant", "pairs"] + [f"{p}%" for p in pcts]
    for level, groups_l in summary_levels:
        md.append(f"### {time_titles[level]}\n")
        rows = []
        for item in sorted(groups_l, key=sort_group_key):
            key, variant = item
            npairs, cells = time_mean_rows(groups_l[item], pcts)
            map_, cong, n, k = key
            rows.append([map_, cong, n, k, variant, npairs] + cells)
            for pct in pcts:
                vals = [p["diff_at"][pct] for p in groups_l[item] if pct in p["diff_at"]]
                over_time_csv.append([level, map_, cong, n, k, variant, pct, len(vals),
                                      statistics.fmean(vals) if vals else ""])
        if not multi_map:
            rows = [r[1:] for r in rows]
        hdr = th if multi_map else th[1:]
        md.append(md_table(hdr, rows) if rows and pcts else "(no data)")
        md.append("")

    (args.out / "summary.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    with (args.out / "paired_final.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["level", "map", "congestion", "n", "k", "variant", "pairs", "wins", "ties",
                    "losses", "mean_diff", "median_diff", "ci_lo", "ci_hi",
                    "mean_diff_pct_of_first_plan", "sign_test_p"])
        w.writerows(final_csv)
    with (args.out / "paired_over_time.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["level", "map", "congestion", "n", "k", "variant", "time_pct", "pairs",
                    "mean_diff"])
        w.writerows(over_time_csv)

    figures = make_figures(runs, pairs, pcts, args.boot, args.seed, args.out)

    # ---- terminal summary
    print(f"Read {len(runs)} runs from {len(paths)} file(s); variants: {', '.join(variants)}; "
          f"{len(pairs)} paired comparisons with BASE.")
    for n_ in notes:
        print(f"  note: {n_}")
    print("Paired difference in final cost = BASE minus variant (positive = variant better).")
    for level, label in (("overall", "overall"), ("per congestion", "congestion"),
                         ("per n", "n")):
        for item in sorted(stats_by_level.get(level, {}), key=sort_group_key):
            key, variant = item
            st = stats_by_level[level][item]
            tag = ("all" if level == "overall" else
                   f"{label} {key[1] if level == 'per congestion' else key[2]}")
            if multi_map:
                tag = f"{key[0]} {tag}"
            print(f"  {tag:<18} {variant:<10} pairs={st['pairs']:<4} "
                  f"W/T/L={st['wins']}/{st['ties']}/{st['losses']}  "
                  f"mean={fs(st['mean'], 2)}  CI=[{fs(st['ci_lo'], 2)}, {fs(st['ci_hi'], 2)}]  "
                  f"p={fp(st['p'])}")
    print(f"Wrote {args.out / 'summary.md'}, paired_final.csv, paired_over_time.csv"
          + (f", and {len(figures)} figure(s): {', '.join(figures)}" if figures else "."))
    return 0


if __name__ == "__main__":
    sys.exit(main())
