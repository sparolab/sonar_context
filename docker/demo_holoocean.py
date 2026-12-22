"""Place recognition of the ICRA 2023 paper on the authors' HoloOcean sample, compared with Fig. 4 of the paper."""
import argparse
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import sonar_context as v2
from pr_curve import candidates, curve, recall_at_full_precision

RADIUS = 3.0          # m, correct match (paper, Sec. V-A)
PAPER_FINAL = 0.586   # Fig. 4(e), top: precision with every candidate accepted
PAPER_RECALL = 0.931  # Fig. 4(e), top: largest recall at precision 1 (visible curve)
# The pass criterion was fixed before the first run with a misread value: the PDF holds older copies of the
# plot under the visible one, and 0.853 comes from a hidden copy. The criterion was not changed afterwards.
CRITERION_RECALL = 0.853


def stack(folder, n):
    return np.stack([np.load(folder / f"{i}.npy") for i in range(n)])


def run_v1(data, v1, work):
    """The v1.0.0 scripts, unmodified: descriptors from the images, then main.py with holoocean.txt."""
    code = work / "v1"
    shutil.copytree(v1, code)
    subprocess.run([sys.executable, "img2scpk.py", "--input_img_dir", f"{data}/image/",
                    "--sc_dir", f"{work}/SC/", "--pk_dir", f"{work}/PK/"],
                   cwd=code / "generation", check=True, stderr=subprocess.DEVNULL)
    (code / "Datasets" / "HOLOOCEAN").symlink_to(data)
    out = subprocess.run([sys.executable, "main.py", "holoocean.txt"], cwd=code / "place_recognition",
                         check=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True).stdout
    return [(int(q), int(m)) for q, m in re.findall(r"Loop event detected:\s+(\d+) (\d+) ", out)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", required=True, type=Path)
    p.add_argument("--v1", required=True, type=Path)
    a = p.parse_args()
    data = a.data.resolve()
    sys.path.insert(0, str(a.v1 / "place_recognition"))
    from utils.SonarContextManager import col_distance_sc

    n = len(list((data / "image").glob("*.png")))
    xy = np.loadtxt(data / "pose" / "pose.csv", delimiter=",")[::10][:, [3, 7]]  # as holoocean.txt
    ref_sc, ref_pk = stack(data / "SC", n), stack(data / "PK", n)
    with tempfile.TemporaryDirectory() as tmp:
        loops = run_v1(data, a.v1, Path(tmp))
        sc, pk = stack(Path(tmp) / "SC", n), stack(Path(tmp) / "PK", n)
    d_sc, d_pk = np.abs(sc - ref_sc).max(), np.abs(pk - ref_pk).max()
    print(f"[demo] {n} images, Sonar Context {sc.shape[1:]}; max difference from the released files: "
          f"SC {d_sc:.3g}, polar key {d_pk:.3g}")

    def gap(q, m):
        return float(np.linalg.norm(xy[q] - xy[m]))

    good = sum(gap(q, m) < RADIUS for q, m in loops)
    print(f"[demo] v1.0.0 main.py holoocean.txt: {len(loops)} loops, {good} within {RADIUS:g} m")

    pairs = candidates(sc, pk)
    correct = [gap(q, m) < RADIUS for q, m in pairs]
    methods = {
        "v1.0.0 (paper code)": [col_distance_sc(sc[m], sc[q]) for q, m in pairs],
        "v2 package": [v2.column_distance(sc[m], sc[q])[0] for q, m in pairs],
        "v2, no shifting": [v2.column_distance(sc[m], sc[q], 0.0)[0] for q, m in pairs],
    }
    result = {}
    for name, dist in methods.items():
        precision, recall = curve(dist, correct)
        result[name] = recall_at_full_precision(precision, recall), float(precision[-1])
        print(f"[demo] {name:20s}: recall at precision 1 = {result[name][0]:.3f}, "
              f"precision with all {len(pairs)} candidates = {result[name][1]:.3f}")
    print(f"[demo] {'paper, Fig. 4(e)':20s}: recall at precision 1 = {PAPER_RECALL:.3f}, "
          f"precision with all candidates = {PAPER_FINAL:.3f}")

    r, final = result["v1.0.0 (paper code)"]
    checks = {
        "A1 descriptors equal the released ones": max(d_sc, d_pk) <= 1e-9,
        "A2 final precision 0.586 +- 0.01": abs(final - PAPER_FINAL) <= 0.01,
        "A3 recall at precision 1 0.853 +- 0.05": abs(r - CRITERION_RECALL) <= 0.05,
        "A4 >= 95 % of the loops of main.py correct": bool(loops) and good >= 0.95 * len(loops),
    }
    for name, ok in checks.items():
        print(f"[demo] {'ok  ' if ok else 'FAIL'} {name}")
    print(f"[demo] info A3 against the visible curve: {r:.3f} vs {PAPER_RECALL:.3f} (difference {r - PAPER_RECALL:+.3f})")
    passed = all(checks.values())
    note = ""
    if [name for name, ok in checks.items() if not ok] == ["A3 recall at precision 1 0.853 +- 0.05"]:
        note = (" (only A3, whose reference value we misread before the first run; against the visible curve of "
                f"Fig. 4(e) the difference is {r - PAPER_RECALL:+.3f})")
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}{note}")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
