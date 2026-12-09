"""Fingertip force sensor analysis of the Nov 28 teleoperation demonstrations.

Reproduces the force sensor numbers in the final report (experiment 2):
  - per object, how often each fingertip sensor touched while the hand held the object
  - how often no sensor touched at all (ball: 73% of successful grasps)
  - grasped-object classification, leave-one-demonstrator-out:
    servo angles only 37.7%, fingertip force only 48.2%, both 50.7% (chance 25%)

Rules (same as the figures in the report):
  - grasps: the Nov 28 logs, with the same demonstrator list and exclusion list as the
    training dataset (src/dataset_rules.py), objects 1-4, successful grasps only
  - "holding window": the last 2 s of a grasp, i.e. the 2 s after the person let go
  - a fingertip touched if its raw sensor value exceeded 50 at any time in the window
    (about 0.1 N, extrapolated from a scale calibration at values 250 to 380)
  - classification features: the window mean of the 4 force values and/or the 8 servo
    angles, standardized on the training demonstrators; each held-out grasp is assigned
    the object whose mean pattern (centroid) is nearest

The demonstration logs (robot camera video, servo angles, force) are not published, so
this script cannot be run from this repository alone. The output it produced is saved
next to it as force_sensor_1128.json (totals only, no per-demonstrator counts).

  python analysis/force_sensor_analysis.py <folder with demo_1128_*.csv/.json, who_1128.txt, exclude_1128.txt>
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import dataset_rules  # noqa: E402

OBJECTS = [1, 2, 3, 4]                       # 1 cup, 2 plastic bottle, 3 ball, 4 cube
FINGERS = ("Index", "Middle", "Ring", "Thumb")
TOUCH = 50.0
HOLD_S = 2.0


def load_log(csv_path):
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    def col(k):
        return np.array([float(r[k]) if r.get(k) not in (None, "", "nan") else np.nan for r in rows])
    cols = {"t": col("t")}
    for fi in FINGERS:
        cols["fsr_" + fi] = col("fsr_" + fi)
    for i in range(1, 9):
        cols[f"pos_{i}"] = col(f"pos_{i}")
    return cols


def holding_windows(logs):
    """successful grasps -> list of dict(obj, person, fsr_max[4], fsr_mean[4], pos_mean[8])"""
    items, skipped = dataset_rules.grasps(logs, include_failed=False, objects=OBJECTS)
    cache, out = {}, []
    for g in items:
        if g["stem"] not in cache:
            cache[g["stem"]] = load_log(Path(logs) / f"{g['stem']}.csv")
        c = cache[g["stem"]]
        w = (c["t"] >= g["end_t"] - HOLD_S) & (c["t"] <= g["end_t"])
        if w.sum() < 3:
            continue
        fsr = np.stack([c["fsr_" + fi][w] for fi in FINGERS], 1)
        pos = np.stack([c[f"pos_{i}"][w] for i in range(1, 9)], 1)
        if not np.isfinite(fsr).any(0).all():
            continue
        out.append(dict(obj=g["obj"], person=g["person"],
                        fsr_max=np.nanmax(fsr, 0), fsr_mean=np.nanmean(fsr, 0), pos_mean=np.nanmean(pos, 0)))
    return out, skipped


def leave_one_person_out(X, y, groups):
    pred = np.zeros_like(y)
    for p in sorted(set(groups)):
        tr, te = groups != p, groups == p
        mu, sd = X[tr].mean(0), X[tr].std(0) + 1e-6
        Z = (X - mu) / sd
        keys = [o for o in OBJECTS if (tr & (y == o)).any()]
        C = np.array([Z[tr & (y == o)].mean(0) for o in keys])
        d = ((Z[te][:, None, :] - C[None]) ** 2).sum(-1)
        pred[te] = np.array(keys)[d.argmin(1)]
    return float((pred == y).mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", help="folder with demo_1128_*.csv/.json, who_1128.txt, exclude_1128.txt")
    ap.add_argument("--out", default=str(Path(__file__).with_name("force_sensor_1128.json")))
    a = ap.parse_args()

    eps, skipped = holding_windows(a.logs)
    alias = {p: f"op{i + 1}" for i, p in enumerate(dict.fromkeys(e["person"] for e in eps))}
    names = dataset_rules.OBJECTS
    y = np.array([e["obj"] for e in eps])
    groups = np.array([alias[e["person"]] for e in eps])

    contact, none_touched, n_obj = {}, {}, {}
    for o in OBJECTS:
        M = np.array([e["fsr_max"] > TOUCH for e in eps if e["obj"] == o])
        n_obj[names[o]] = int(len(M))
        contact[names[o]] = {fi: round(100.0 * float(M[:, j].mean()), 1) for j, fi in enumerate(FINGERS)}
        none_touched[names[o]] = round(100.0 * float((~M.any(1)).mean()), 1)

    F = np.array([e["fsr_mean"] for e in eps])
    P = np.array([e["pos_mean"] for e in eps])
    acc = {"servo angles only": leave_one_person_out(P, y, groups),
           "fingertip force only": leave_one_person_out(F, y, groups),
           "both": leave_one_person_out(np.hstack([F, P]), y, groups)}

    result = {
        "source": "Nov 28, 2026 teleoperated demonstrations, successful grasps, objects 1-4",
        "successful_grasps": int(len(eps)),
        "grasps_per_object": n_obj,
        "demonstrators": len(alias),
        "touch_rule": f"raw value > {TOUCH:g} at any time in the last {HOLD_S:g} s of the grasp",
        "contact_rate_percent": contact,
        "no_sensor_touched_percent": none_touched,
        "classification": {
            "method": "nearest object centroid on standardized window means, leave one demonstrator out "
                      f"({len(alias)} folds)",
            "chance_percent": 25.0,
            "accuracy_percent": {k: round(100.0 * v, 1) for k, v in acc.items()},
        },
    }
    Path(a.out).write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
