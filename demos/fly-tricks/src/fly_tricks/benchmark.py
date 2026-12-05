"""Benchmark: teach a robot 7 tricks, one hand gesture each, one after another.

  uv run python -m fly_tricks.benchmark [--people 20] [--shots 1]

For each simulated person (own speed and depth style): teach trick 1 with `shots` examples,
then trick 2, ... trick 7 (class-incremental, like teaching a dog). After each new trick, test
every trick taught so far on 20 fresh gestures from the same person. Reports final accuracy,
the accuracy on the FIRST trick after all others were taught (forgetting), and the cost.
Writes demos/fly-tricks/results/benchmark.json.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from .baselines import MLP, NearestNeighbour
from .mb import MBPack, MushroomBody, sense_module

OUT = Path(__file__).resolve().parents[2] / "results"


def models(pack, seed, sense):
    return {
        "fly_mb_connectome": MushroomBody(pack, "connectome", seed, sense=sense),
        "fly_mb_shuffled": MushroomBody(pack, "shuffled", seed, sense=sense),
        "fly_mb_random_dense": MushroomBody(pack, "random_dense", seed, sense=sense),
        "fly_mb_no_apl": MushroomBody(pack, "no_apl", seed, sense=sense),
        "mlp_online": MLP(mode="online", seed=seed),
        "mlp_replay": MLP(mode="replay", seed=seed),
        "nearest_neighbour": NearestNeighbour(),
    }


def run(people=20, shots=1, n_test=20, seed0=0, sense="touch"):
    pack = MBPack.load()
    S = sense_module(sense)
    GESTURES, encode_gesture, make, person_style = S.GESTURES, S.encode_gesture, S.make, S.person_style
    names = list(GESTURES)
    acc_final, acc_first, curve, t_learn = {}, {}, {}, {}
    costs = {}
    for p in range(people):
        rng = np.random.default_rng(1000 + p + seed0)
        style = person_style(rng)
        test = {g: [encode_gesture(make(g, rng, style)) for _ in range(n_test)] for g in names}
        teach = {g: [encode_gesture(make(g, rng, style)) for _ in range(shots)] for g in names}
        ms = models(pack, p, sense)
        for key, m in ms.items():
            cv = []
            tl = 0.0
            for k, g in enumerate(names):
                t0 = time.perf_counter()
                for x in teach[g]:
                    m.learn(x, g)
                tl += time.perf_counter() - t0
                seen = names[: k + 1]
                hits = [m.predict(x)[0] == h for h in seen for x in test[h]]
                cv.append(float(np.mean(hits)))
            first = float(np.mean([m.predict(x)[0] == names[0] for x in test[names[0]]]))
            acc_final.setdefault(key, []).append(cv[-1])
            acc_first.setdefault(key, []).append(first)
            curve.setdefault(key, []).append(cv)
            t_learn.setdefault(key, []).append(tl / len(names) * 1e3)
            costs[key] = m.cost(len(names))
    res = {
        "sense": sense,
        "people": people,
        "shots": shots,
        "tricks": names,
        "chance": 1 / len(names),
        "models": {
            k: {
                "final_accuracy": float(np.mean(acc_final[k])),
                "final_accuracy_sd": float(np.std(acc_final[k])),
                "first_trick_after_all": float(np.mean(acc_first[k])),
                "accuracy_curve": np.mean(curve[k], 0).round(3).tolist(),
                "ms_to_learn_one_trick_laptop": float(np.mean(t_learn[k])),
                **costs[k],
            }
            for k in acc_final
        },
        "pack": pack.meta,
    }
    return res


def table(res):
    print(f"\n[{res['sense']}] {res['people']} people x 7 tricks, {res['shots']} shot(s) each, taught one after another"
          f" (chance {res['chance']:.2f})")
    print(f"{'model':22s} {'final acc':>9s} {'trick1 at end':>13s} {'learn ms':>9s} {'MACs/infer':>10s} {'learn MACs':>11s} {'mem B':>7s}")
    for k, v in res["models"].items():
        print(f"{k:22s} {v['final_accuracy']:9.2f} {v['first_trick_after_all']:13.2f}"
              f" {v['ms_to_learn_one_trick_laptop']:9.2f} {v.get('macs_inference', 0):10d}"
              f" {v.get('macs_learning_total', v.get('ops_learning_one_trick', 0) * 7):11d}"
              f" {v.get('memory_bytes_int8', 0):7d}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--people", type=int, default=20)
    ap.add_argument("--shots", type=int, nargs="+", default=[1, 3])
    ap.add_argument("--sense", default="touch", choices=("touch", "ir"))
    a = ap.parse_args(argv)
    OUT.mkdir(exist_ok=True)
    allres = {}
    for s in a.shots:
        r = run(a.people, s, sense=a.sense)
        table(r)
        allres[f"shots_{s}"] = r
    (OUT / f"benchmark_{a.sense}.json").write_text(json.dumps(allres, indent=1))
    print("wrote", OUT / f"benchmark_{a.sense}.json")


if __name__ == "__main__":
    main()
