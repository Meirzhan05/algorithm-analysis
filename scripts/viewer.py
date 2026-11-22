"""Local viewer: watch BASE, DIST and RES work on a map you choose.

    python3 scripts/viewer.py

Then open http://127.0.0.1:8765 in a browser. The server only listens on this
computer. It uses the same algorithm code as the experiments and records
every attempt so the page can replay it.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from mapf_lns import Grid, Mode, initial_plan, is_valid, run_lns  # noqa: E402
from mapf_lns.experiments import grid_rows, make_grid, make_instance  # noqa: E402

PAGE = ROOT / "viewer" / "index.html"

MAX_SIDE = 80          # largest map side the viewer accepts
MAX_ROBOTS = 300
MAX_ATTEMPTS = 20000   # per variant
MAX_SECONDS = 10.0     # per variant

OUTCOME_CODES = {
    "dist_skip": "D", "certify_reject": "C", "repair_failed": "F",
    "not_better": "N", "accepted": "A",
}


def build_grid(req: dict) -> Grid:
    rows = req.get("rows")
    grid = Grid([str(r) for r in rows]) if rows else make_grid(dict(req.get("map") or {}))
    if grid.width > MAX_SIDE or grid.height > MAX_SIDE:
        raise ValueError(f"the map is too large for the viewer (limit {MAX_SIDE} per side)")
    return grid


def handle_map(req: dict) -> dict:
    grid = build_grid(req)
    return {"rows": grid_rows(grid), "free_cells": grid.num_free}


def handle_run(req: dict) -> dict:
    grid = build_grid(req)
    spec = dict(req.get("map") or {})
    n = int(req.get("n", 8))
    k = int(req.get("k", 4))
    seed = int(req.get("seed", 0))
    if not 1 <= n <= MAX_ROBOTS:
        raise ValueError(f"the number of robots must be between 1 and {MAX_ROBOTS}")
    if not 1 <= k <= n:
        raise ValueError("the group size k must be between 1 and the number of robots")

    budget = dict(req.get("budget") or {})
    if budget.get("type") == "time":
        time_limit = min(max(float(budget.get("value", 1.0)), 0.05), MAX_SECONDS)
        max_attempts = MAX_ATTEMPTS
    else:
        time_limit = MAX_SECONDS
        max_attempts = min(max(int(budget.get("value", 300)), 1), MAX_ATTEMPTS)
    certify_limit = int(req.get("certify_limit") or 0) or None

    room_w = int(spec.get("room_w", 6)) if spec.get("kind", "bottleneck") == "bottleneck" and not req.get("rows") \
        else None
    inst = make_instance(grid, n, seed, placement=req.get("placement", "sides"), room_w=room_w)
    first = initial_plan(inst, seed, str(req.get("initial", "auto")))
    if first is None:
        raise ValueError(
            "Could not build a first plan for these settings. "
            "Try fewer robots, a larger map, or another first-plan method."
        )
    p0, method = first

    runs = {}
    for mode in Mode:
        events: list[dict] = []

        def record(e: dict, events=events) -> None:
            item = {
                "a": e["attempt"], "t": round(e["time"], 5), "g": e["group"],
                "o": e["old_cost"], "l": e["lower_bound"],
                "r": OUTCOME_CODES[e["outcome"]], "c": e["total_cost"],
            }
            if "new_cost" in e:
                item["n"] = e["new_cost"]
            if "new_paths" in e:
                item["p"] = {str(i): p for i, p in e["new_paths"].items()}
            events.append(item)

        plan, stats = run_lns(
            inst, p0, mode=mode, group_size=k, max_attempts=max_attempts,
            time_limit=time_limit, certify_expansion_limit=certify_limit, seed=seed,
            on_event=record,
        )
        s = asdict(stats)
        s.pop("cost_trace")
        s["valid"] = is_valid(inst, plan)
        runs[mode.value] = {"events": events, "stats": s}

    return {
        "rows": grid_rows(grid), "width": grid.width, "height": grid.height,
        "starts": list(inst.starts), "goals": list(inst.goals), "horizon": inst.horizon,
        "n": n, "k": k, "seed": seed, "initial_paths": p0, "initial_method": method,
        "initial_cost": runs["BASE"]["stats"]["initial_cost"], "runs": runs,
    }


class Handler(BaseHTTPRequestHandler):
    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path.split("?")[0] in ("/", "/index.html"):
            self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self) -> None:  # noqa: N802
        routes = {"/api/map": handle_map, "/api/run": handle_run}
        fn = routes.get(self.path)
        if fn is None:
            self._send(404, b"not found", "text/plain")
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            req = json.loads(self.rfile.read(length) or b"{}")
            out, code = fn(req), 200
        except (ValueError, KeyError, TypeError) as exc:
            out, code = {"error": str(exc)}, 400
        self._send(code, json.dumps(out).encode(), "application/json")

    def log_message(self, fmt: str, *args) -> None:
        pass


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"MAPF-LNS viewer: http://127.0.0.1:{args.port}  (Ctrl+C to stop)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
