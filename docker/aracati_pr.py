"""Precision-recall on Aracati 2017 with the ICRA 2023 code, compared with Fig. 4(e) and Fig. 5 of the paper.

    python3 docker/aracati_pr.py <folder written by aracati_extract.py>
"""
import sys
from pathlib import Path

import numpy as np

import sonar_context as v2
from pr_curve import candidates, curve, precision_at_recall, recall_at_full_precision

RADIUS = 6.0  # m (paper, Sec. V-A)
PAPER_R04, PAPER_FINAL, TOLERANCE = 0.821, 0.388, 0.08


def main():
    sys.path.insert(0, "/opt/v1/place_recognition")
    from utils.SonarContextManager import col_distance_sc

    values = {}
    for sampling in ("1m", "uniform"):
        d = np.load(Path(sys.argv[1]) / f"polar_{sampling}.npz")
        xy = d["xy"]
        # patch maximum: checked to equal the v1.0.0 script on the HoloOcean sample (check A1 of demo_holoocean.py)
        sc = np.stack([v2.sonar_context(p, (4, 4)) for p in d["polar"]])
        pk = sc.mean(axis=2)
        pairs = candidates(sc, pk)
        correct = [np.linalg.norm(xy[q] - xy[m]) < RADIUS for q, m in pairs]
        methods = {
            "v1.0.0": [col_distance_sc(sc[m], sc[q]) for q, m in pairs],
            "v2": [v2.column_distance(sc[m], sc[q])[0] for q, m in pairs],
            "v2, no shifting": [v2.column_distance(sc[m], sc[q], 0.0)[0] for q, m in pairs],
        }
        for name, dist in methods.items():
            p, r = curve(dist, correct)
            values[sampling, name] = precision_at_recall(p, r, 0.4), float(p[-1])
            print(f"[aracati] {sampling:7s} {len(sc)} images, {name:15s}: precision at recall 0.4 = "
                  f"{values[sampling, name][0]:.3f}, with all {len(pairs)} candidates = {values[sampling, name][1]:.3f}, "
                  f"recall at precision 1 = {recall_at_full_precision(p, r):.3f}")
    print(f"[aracati] paper: precision at recall 0.4 = {PAPER_R04} (no shifting 0.556), with all candidates = {PAPER_FINAL}")
    r04, final = values["1m", "v1.0.0"]
    passed = abs(r04 - PAPER_R04) <= TOLERANCE and abs(final - PAPER_FINAL) <= TOLERANCE
    print(f"[aracati] RESULT: {'PASS' if passed else 'FAIL'}")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
