#!/usr/bin/env python3
"""Headless Bench-MR demo (reduced version of the CI script python/benchmark_corridor.py).

Uses the upstream Python front-end (python/mpb.py) to run the `benchmark` executable on a
procedurally generated corridor grid with Reeds-Shepp steering for several planners, then
summarises the JSON results per planner, renders the upstream statistics/trajectory plots and
prints "[demo] RESULT: PASS|FAIL" (exit code 0|1).

Environment variables: DEMO_RUNS [3], DEMO_TIME [3.0], DEMO_PLANNERS [comma list],
DEMO_STEER [reeds_shepp], DEMO_OUT [new temporary directory], DEMO_MIN_PLANNERS [half of them].
"""
import json
import math
import os
import sys
import tempfile
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "python"))

import mpb as mpb_module  # noqa: E402

DEFAULT_PLANNERS = ("rrt,rrt_star,informed_rrt_star,sorrt_star,prm_star,cforest,bfmt,"
                    "spars2,sbpl_adstar,sbpl_mha")


def summarise(results_file):
    """Collect per-planner statistics from a Bench-MR results JSON file."""
    with open(results_file) as f:
        data = json.load(f)
    table = {}
    for run in data.get("runs", []):
        for planner, plan in run.get("plans", {}).items():
            stats = (plan or {}).get("stats") or {}
            row = table.setdefault(planner, {"runs": 0, "found": 0, "exact": 0, "free": 0,
                                             "length": [], "time": [], "cusps": []})
            row["runs"] += 1
            row["time"].append(stats.get("planning_time", float("nan")))
            if stats.get("path_found"):
                row["found"] += 1
                row["length"].append(stats.get("path_length", float("nan")))
                cusps = stats.get("cusps", [])
                row["cusps"].append(len(cusps) if isinstance(cusps, list) else cusps)
                if not stats.get("path_collides", False):
                    row["free"] += 1
            if stats.get("path_found") and stats.get("exact_goal_path"):
                row["exact"] += 1
    return data, table


def mean(xs):
    xs = [x for x in xs if isinstance(x, (int, float)) and not math.isnan(x)]
    return sum(xs) / len(xs) if xs else float("nan")


def run_steering(steering, planners, runs, max_time, out_dir, min_planners):
    """Run one MPB instance (all planners) for one steer function; return True on PASS."""
    tag = "demo_" + steering
    m = mpb_module.MPB()
    m.set_corridor_grid_env(radius=3)
    m.set_planners(planners)
    m.set_steer_functions([steering])
    m["max_planning_time"] = max_time
    t0 = time.time()
    code = m.run(id=tag, runs=runs, subfolder=out_dir, show_progress_bar=False,
                 shuffle_planners=False)
    print("[demo] [%s] benchmark finished in %.1f s (exit code %s); results: %s"
          % (steering, time.time() - t0, code, os.path.abspath(m.results_filename)), flush=True)
    if not os.path.exists(m.results_filename):
        print("[demo] [%s] no results file written" % steering)
        return False

    data, table = summarise(m.results_filename)
    env = data["runs"][0].get("environment", {}) if data.get("runs") else {}
    print("[demo] [%s] environment: %s %sx%s" % (
        steering, env.get("generator", env.get("type", "?")), env.get("width", "?"),
        env.get("height", "?")))
    print("[demo] [%s] %-16s %4s %5s %5s %9s %8s %8s %5s" % (
        steering, "planner", "runs", "found", "exact", "coll.free", "length", "time[s]", "cusps"))
    ok_planners = 0
    for planner in sorted(table):
        r = table[planner]
        print("[demo] [%s] %-16s %4i %5i %5i %9i %8.2f %8.3f %5.1f" % (
            steering, planner, r["runs"], r["found"], r["exact"], r["free"], mean(r["length"]),
            mean(r["time"]), mean(r["cusps"])))
        if r["exact"] > 0:
            ok_planners += 1

    try:
        stats_png = os.path.join(out_dir, tag + "_stats.png")
        traj_png = os.path.join(out_dir, tag + "_trajectories.png")
        m.plot_planner_stats(headless=True, silence=True, max_plots_per_line=4)
        plt.savefig(stats_png, dpi=100)
        plt.close("all")
        m.visualize_trajectories(headless=True, silence=True, max_plots_per_line=4)
        plt.savefig(traj_png, dpi=100)
        plt.close("all")
        print("[demo] [%s] plots: %s, %s" % (steering, stats_png, traj_png))
    except Exception as err:  # plotting is a convenience, not part of the PASS criterion
        print("[demo] [%s] plotting failed: %r" % (steering, err))

    passed = ok_planners >= min_planners
    print("[demo] [%s] %i/%i planners reached the exact goal in at least one run (need %i)"
          % (steering, ok_planners, len(planners), min_planners), flush=True)
    return passed


def main():
    runs = int(os.environ.get("DEMO_RUNS", "3"))
    max_time = float(os.environ.get("DEMO_TIME", "3.0"))
    planners = [p.strip() for p in os.environ.get("DEMO_PLANNERS", DEFAULT_PLANNERS).split(",")
                if p.strip()]
    steerings = [s.strip() for s in os.environ.get("DEMO_STEER", "reeds_shepp").split(",")
                 if s.strip()]
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="benchmr_demo_")
    os.makedirs(out_dir, exist_ok=True)
    min_planners = int(os.environ.get("DEMO_MIN_PLANNERS", str(max(1, len(planners) // 2))))

    # mpb.py resolves the binary and its template relative to python/ ("../bin")
    os.chdir(os.path.join(REPO, "python"))

    print("[demo] Bench-MR corridor benchmark: planners=%s steer=%s runs=%i max_planning_time=%.1fs"
          % (",".join(planners), ",".join(steerings), runs, max_time), flush=True)
    # one MPB per steer function: mpb.py kills a benchmark after 2 * max_planning_time * runs,
    # which does not account for several steer functions in one configuration
    results = {s: run_steering(s, planners, runs, max_time, out_dir, min_planners)
               for s in steerings}
    passed = all(results.values())
    print("[demo] steer functions passed: %s" % ", ".join(
        "%s=%s" % (s, "yes" if ok else "no") for s, ok in results.items()))
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
