"""Benchmark from real robot runs of fly_pursuit.walk (one CSV per run, see --log).

  uv run python -m fly_pursuit.walk_bench runs/fly-walk-*.csv

Protocol (same for every controller): the red card is put down in view, at a new place each
time (left, right, ahead; 50-80 cm). A "trial" starts when red appears after at least 1 s
without it, and ends when the dog sits next to it ("arrived") or after 30 s, or when the red is
lost for more than 3 s. Reported per controller:
  trials, reached (% of trials ending in "arrived"), median time to reach (s),
  mean |bearing| while the red is seen (deg, lower = the dog faces it),
  % of seen time with |bearing| < 10 deg,
  % of turn decisions toward the red (sign of turn = sign of bearing, |bearing| > 4 deg).
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict
from statistics import median


def load(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def trials(rows, gap_s=1.0, max_s=30.0, lost_s=3.0):
    out, cur, last_seen = [], None, None
    for r in rows:
        t = float(r["t"])
        seen = r["bearing_deg"] != ""
        if cur is None:
            if seen and (last_seen is None or t - last_seen >= gap_s):
                cur = {"t0": t, "end": None, "reached": False}
        else:
            if r["state"] == "arrived":
                cur.update(end=t, reached=True)
            elif t - cur["t0"] > max_s or (last_seen is not None and t - last_seen > lost_s):
                cur["end"] = t
            if cur["end"] is not None:
                out.append(cur)
                cur = None
        if seen:
            last_seen = t
    return out


def summarise(rows):
    tr = trials(rows)
    seen = [r for r in rows if r["bearing_deg"] != ""]
    b = [abs(float(r["bearing_deg"])) for r in seen]
    dec = [(float(r["bearing_deg"]), float(r["turn"])) for r in seen if abs(float(r["bearing_deg"])) > 4]
    toward = [1.0 if bd * tn > 0 else 0.0 for bd, tn in dec]
    reached = [x for x in tr if x["reached"]]
    return {
        "trials": len(tr),
        "reached_pct": 100 * len(reached) / len(tr) if tr else float("nan"),
        "median_time_s": median(x["end"] - x["t0"] for x in reached) if reached else float("nan"),
        "mean_abs_bearing": sum(b) / len(b) if b else float("nan"),
        "within10_pct": 100 * sum(x < 10 for x in b) / len(b) if b else float("nan"),
        "toward_pct": 100 * sum(toward) / len(toward) if toward else float("nan"),
        "seconds": float(rows[-1]["t"]) if rows else 0.0,
    }


def main(argv=None):
    paths = (argv or sys.argv[1:])
    by = defaultdict(list)
    for p in paths:
        rows = load(p)
        if rows:
            by[rows[0]["controller"]].append(rows)
    print("| Controller | Runs | Trials | Reached red | Median time to reach | Mean abs bearing "
          "| Within 10 deg | Turns toward red |")
    print("|---|---|---|---|---|---|---|---|")
    for ctl, runs in by.items():
        rows = [r for run in runs for r in run]
        s = summarise(rows)
        print(f"| {ctl} | {len(runs)} | {s['trials']} | {s['reached_pct']:.0f} % | "
              f"{s['median_time_s']:.1f} s | {s['mean_abs_bearing']:.1f} deg | "
              f"{s['within10_pct']:.0f} % | {s['toward_pct']:.0f} % |")


if __name__ == "__main__":
    main()
