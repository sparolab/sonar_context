---
venue: ICRA
year: 2023
repo: sparolab__sonar_context
url: https://github.com/sparolab/sonar_context
commit: 0d45be4
paper: Robust Imaging Sonar-based Place Recognition and Localization in Underwater Environments
languages: Python, C++
ros: ROS 1 Noetic (upstream SLAM image); the added demo needs no ROS
upstream_docker: "docker/Dockerfile.slam (Noetic) works, built with -j3 instead of -j8 and ninja's default; docker/Dockerfile.slam-ros2 not tried"
replication_files: docker/Dockerfile.demo, docker/run_demo.sh, docker/fetch_holoocean.py, docker/demo_holoocean.py, docker/pr_curve.py, docker/aracati_extract.py, docker/aracati_pr.py
base_image: python:3.10-slim-bookworm (demo); osrf/ros:noetic-desktop-full (upstream SLAM image)
gpu_required: "no"
data: "downloaded: authors' HoloOcean sample (67 MB, Google Drive) and the public Aracati 2017 bag (9.7 GB, Google Drive)"
demo: C++ and Python tests, then the ICRA 2023 code (tag v1.0.0) and the v2 package on the authors' HoloOcean sample, compared with Fig. 4 of the paper; Aracati 2017 precision-recall and SLAM as separate commands
run_command: docker build -f docker/Dockerfile.demo -t sonar-context:demo . && docker run --rm sonar-context:demo
result: partial
result_detail: "HoloOcean (v1.0.0): descriptors identical to the released ones, 116/198 candidates correct (0.586, paper 0.586), 108/108 loops correct, recall at precision 1 0.957 (paper 0.931); the demo prints FAIL because its criterion (0.853 +- 0.05) was fixed from a misread hidden curve. Aracati place recognition FAIL: precision at recall 0.4 0.677 (paper 0.821), all candidates 0.278 (paper 0.388). Aracati SLAM, upstream launch, 2 runs: APE 1.91 and 1.98 m with loops (README 1.91), DISO alone 6.82 and 5.89 m (README 4.54)"
fixes: "upstream SLAM image built from a clone with submodules, jobs capped to 3; paper code taken from tag v1.0.0; Matplotlib Agg; downloader for the Google Drive folder; own polar resampling and keyframe sampling for Aracati (polar_image.zip has no link)"
image_size: 754 MB (demo); 5.65 GB (upstream SLAM image)
build_minutes: 2 (demo); 20 (SLAM image)
work_minutes: 60 (plus 110 of bag playback)
date: "2026-12-22"
---

## Summary

Sonar Context turns one polar image of a forward-looking sonar into a patch-maximum descriptor and a ring-mean polar key, and finds loops with a k-d tree and a shifted cosine distance. The repository now holds a version 2 rewrite (Python, C++, SLAM); the code of the paper is at tag `v1.0.0`. I checked three things:

| | Measure | Paper / README | Here | Criterion |
| --- | --- | --- | --- | --- |
| A. HoloOcean, v1.0.0 | descriptors against the released files | - | identical | ok |
| | precision, all 198 candidates | 0.586 (Fig. 4e) | 0.586 | ok |
| | recall at precision 1 | 0.931 (Fig. 4e, visible curve) | 0.957 | **FAIL** against the value fixed before the run (0.853 ± 0.05, misread) |
| | loops of `main.py holoocean.txt` | all correct (Fig. 4a) | 108 of 108 correct | ok |
| B. Aracati 2017, v1.0.0, 1 m keyframes | precision at recall 0.4 | 0.821 (Fig. 4e and 5) | 0.677 | **FAIL** (± 0.08) |
| | precision, all candidates | 0.388 (Fig. 4e) | 0.278 | **FAIL** (± 0.08) |
| C. Aracati 2017 SLAM, upstream launch | APE RMSE with loops | 1.91 m (README) | 1.91 m, 1.98 m | ok (< 2.0 m) |
| | APE RMSE, DISO odometry only | 4.54 m (README) | 6.82 m, 5.89 m | loops lower: ok |

The result is partial: HoloOcean and the SLAM agree with the authors' numbers, the Aracati place recognition of the paper was not reached, and KRISO is not public.

## Repository

- `python/sonar_context/`, `cpp/`: version 2 library. `matching.py` lists the fixes over the paper's code (shift read one entry off, shift 0 never tested, the row search compared unshifted rows).
- `applications/slam/`: GTSAM back-end, ROS 1 and ROS 2 nodes; DISO and Aracati2017_DISO are submodules, empty in a plain clone.
- Tag `v1.0.0`: `generation/img2scpk.py` and `place_recognition/main.py` with `holoocean.txt`.

## Steps

1. **Paper.** arXiv 2305.14773. It has no results table; the numbers are in Fig. 4(e), Fig. 5 and Fig. 8.
2. **Data.** The README's Google Drive folder holds 229 HoloOcean images with the authors' SC, PK and poses. The curve steps (1/116 in recall, 0.586 at the end) fit exactly 198 candidates, as this sample gives, so it appears to be the sequence of the paper.

### Pass criteria (written 2026-12-21 23:28, before the first run)

Reference numbers: the curves of Fig. 4(e) are vector graphics in the arXiv PDF, so their vertices were read from the file.

A. HoloOcean (authors' released sample; default demo). PASS needs all four:
   A1. SC and PK regenerated from the released images by the v1.0.0 code equal the released SC/PK (max abs difference <= 1e-9).
   A2. Precision with every candidate accepted = 0.586 +- 0.01 (Fig. 4(e), 3 m radius; the curve steps by 1/116 in recall, so 116 correct of 198).
   A3. Largest recall at precision 1.0, column-distance threshold swept, v1.0.0 code: 0.853 +- 0.05.
   A4. The v1.0.0 `main.py holoocean.txt` runs with the shipped thresholds and >= 95 % of its loops are within 3 m (Fig. 4(a): only green lines).
B. Aracati 2017 precision-recall (6 m radius, v1.0.0 code, patch 4x4, keyframes every 1 m as in the repo's CLI; the paper gives neither
   the keyframe spacing nor the patch size): precision at recall 0.4 = 0.76 +- 0.08 (curve; the text of Fig. 5 says 82.1 %), and precision with every
   candidate accepted = 0.388 +- 0.08.
C. Aracati 2017 SLAM (upstream `docker/Dockerfile.slam`, `aracati2017.launch`, defaults): APE RMSE with loops < 2.0 m ("the loops bring every run
   under 2 m"; README 1.91 m) and lower than the DISO odometry of the same run (README 4.54 m).

Note added on 2026-12-22: the statement in B about the patch size is wrong. The paper does give it, 4 x 4 (Sec. IV-A), which is the
value used here. It does not give the keyframe spacing.

Correction of the reference values, 2026-12-21 23:32, after the first run of A (A3 failed) and before any run of B or C: the PDF holds four stacked
copies of the Fig. 4(e) plots; the values above were read from the first copy, which is hidden under the last one. The visible copy gives, for the
proposed method, HoloOcean recall 0.931 at precision 1 (not 0.853), and Aracati precision 0.821 at recall 0.4 (not 0.76), the 82.1 % printed in Fig. 5.
- A3 is NOT changed (it had already run): it stays FAIL against 0.853 +- 0.05; the corrected value is only reported next to it.
- B had not run: its first number becomes 0.821 +- 0.08; the second (0.388 +- 0.08) is the same in both copies.
- B, information only: the visible curve steps by about 1/337 in recall and ends at 0.388, so about 868 candidates, i.e. about 900 images. A second
  sampling, uniform in time with 898 images, will be reported too; it does not decide PASS.

3. **Demo image.** `docker/Dockerfile.demo` with the versions of the v1.0.0 `requirements.txt`. First run stopped: `ctest` cannot write `Testing/Temporary` as the non-root user (`Cannot create directory`), so the test binary is called directly.
4. **HoloOcean**, run three times with the same numbers (the last one without a mounted folder, so that the container downloaded the sample itself). A3 failed. Looking for the reason showed that the reference had been read from a hidden copy of the plot (see the correction above). The check was left as it was, so the demo prints `RESULT: FAIL`. In this branch only the last printed line was extended, to say why; the image was rebuilt from the branch and the demo rerun, with identical numbers.
5. **Upstream SLAM image.** `docker/Dockerfile.slam` built without errors from a clone with submodules. Only the job counts were changed (`-j8` to `-j3`, `ninja -j3`), in a copy outside the repository. `sonar_context_test_dense`: 3 of 3 ok.
6. **Aracati place recognition.** `polar_image.zip`, named in the README, has no link that I could find, so `aracati_extract.py` resamples the fan images of the bag (848 x 1553) to 750 x 300 polar images. The criterion failed (0.677 is also below the band of the first, misread value, 0.76 ± 0.08). Run twice, identical.
7. **Exploration after the failure of B** (information only, criterion unchanged): two samplings, five patch/near-field settings and both image orientations, with the v2 distance. Best precision at recall 0.4: 0.637; best with all candidates: 0.303. None reached the paper.
8. **Aracati SLAM.** `aracati2017.launch` with its defaults (rate 0.8), `--cpus=3`, two full runs of about 55 minutes. Early in run 1 the DISO poses came at the image rate (5.5 Hz) with about 0.7 CPU in use. Evaluated with the upstream `applications/slam/tools/evaluate.py`.

## Result

HoloOcean (default demo, output of the image built from this branch):

```
all passed
.............                                                            [100%]
13 passed in 0.33s
[demo] 229 images, Sonar Context (128, 128); max difference from the released files: SC 0, polar key 0
[demo] v1.0.0 main.py holoocean.txt: 108 loops, 108 within 3 m
[demo] v1.0.0 (paper code) : recall at precision 1 = 0.957, precision with all 198 candidates = 0.586
[demo] v2 package          : recall at precision 1 = 0.940, precision with all 198 candidates = 0.586
[demo] v2, no shifting     : recall at precision 1 = 0.836, precision with all 198 candidates = 0.586
[demo] paper, Fig. 4(e)    : recall at precision 1 = 0.931, precision with all candidates = 0.586
[demo] ok   A1 descriptors equal the released ones
[demo] ok   A2 final precision 0.586 +- 0.01
[demo] FAIL A3 recall at precision 1 0.853 +- 0.05
[demo] ok   A4 >= 95 % of the loops of main.py correct
[demo] info A3 against the visible curve: 0.957 vs 0.931 (difference +0.026)
[demo] RESULT: FAIL (only A3, whose reference value we misread before the first run; against the visible curve of Fig. 4(e) the difference is +0.026)
```

Aracati 2017 place recognition:

```
[aracati] 1m      596 images, v1.0.0         : precision at recall 0.4 = 0.677, with all 565 candidates = 0.278, recall at precision 1 = 0.025
[aracati] 1m      596 images, v2             : precision at recall 0.4 = 0.618, with all 565 candidates = 0.278, recall at precision 1 = 0.051
[aracati] 1m      596 images, v2, no shifting: precision at recall 0.4 = 0.434, with all 565 candidates = 0.278, recall at precision 1 = 0.057
[aracati] uniform 898 images, v1.0.0         : precision at recall 0.4 = 0.494, with all 867 candidates = 0.221, recall at precision 1 = 0.010
[aracati] uniform 898 images, v2             : precision at recall 0.4 = 0.478, with all 867 candidates = 0.221, recall at precision 1 = 0.068
[aracati] uniform 898 images, v2, no shifting: precision at recall 0.4 = 0.341, with all 867 candidates = 0.221, recall at precision 1 = 0.052
[aracati] paper: precision at recall 0.4 = 0.821 (no shifting 0.556), with all candidates = 0.388
[aracati] RESULT: FAIL
```

Aracati 2017 SLAM (two runs):

```
run 1, 41 loops
odom_poses: ATE RMSE 6.82 m, mean 6.08 m, max 13.59 m (711 keyframes)
poses     : ATE RMSE 1.91 m, mean 1.77 m, max 4.17 m (711 keyframes)
run 2, 40 loops
odom_poses: ATE RMSE 5.89 m, mean 5.19 m, max 12.48 m (706 keyframes)
poses     : ATE RMSE 1.98 m, mean 1.85 m, max 3.94 m (706 keyframes)
```

By ground-truth position, 40 of the 41 loops of run 1 and 39 of the 40 of run 2 join places less than 6 m apart; each run accepted one false loop (about 44 m apart), and the error stayed under 2 m.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/sparolab__sonar_context.git
cd sparolab__sonar_context
docker build -f docker/Dockerfile.demo -t sonar-context:demo .
docker run --rm sonar-context:demo          # downloads the HoloOcean sample; ends with FAIL because of A3, see above
```

Aracati 2017: download the bag (9.7 GB) from the link in https://github.com/matheusbg8/aracati2017 to `<data>/aracati.bag`, then

```bash
git submodule update --init
docker build -f docker/Dockerfile.slam -t sonar-context-slam:noetic .      # upstream file
mkdir -p out
docker run --rm -v <data>:/data:ro -v $PWD/out:/out -v $PWD/docker:/scripts:ro sonar-context-slam:noetic \
    python3 /scripts/aracati_extract.py /data/aracati.bag /out/aracati
docker run --rm -v $PWD/out/aracati:/aracati:ro sonar-context:demo python3 docker/aracati_pr.py /aracati
docker run --rm -v <data>:/data:ro -v $PWD/out:/out sonar-context-slam:noetic \
    roslaunch sonar_context_slam aracati2017.launch bag:=/data/aracati.bag save_dir:=/out/slam
docker run --rm -v $PWD/out:/out sonar-context-slam:noetic \
    python3 /ws/src/sonar_context/applications/slam/tools/evaluate.py /out/slam --gt /out/aracati/pose_gt.txt
```

If the submodules are missing in the replication branch, clone the upstream repository with `--recursive` for the SLAM image. Run as root, the SLAM container writes root-owned files to `out`; `--user $(id -u):$(id -g)` avoids it for the extraction.

## Limitations / notes

- The polar images of Aracati and the keyframe spacing used in the paper are not given (the patch size is: 4 x 4). Do they explain the gap in B? Not confirmed. The end of the paper's curve suggests about 900 images.
- The v2 distance gives 0.940 recall at precision 1 on HoloOcean (v1.0.0: 0.957) and, without shifting, 0.836, the same as the "No Shifting" curve of the paper (0.836).
- The SLAM is version 2 work (DISO odometry, dense verification, iSAM2). The paper's own SLAM (ICP, other odometry, Fig. 8) is not in the repository; the README's 1.91 m is not a number of the paper.
- DISO differs from run to run, as upstream says; its odometry was worse here than in the README in both runs. The cause was not studied.
- Not run: KRISO (private), the AKAZE and Scan Context baselines (no code), ROS 2, multi-session and multi-robot.
- CPU only; at most 3 CPUs and 3 build jobs. Other jobs shared the host, so times are only indicative.

## Reviewer note (2026-12-22)

- Checked against the run logs and a rendered page of the paper: in the visible Fig. 4(e), the proposed method leaves precision 1 at a recall of about 0.93 on HoloOcean and has a precision of about 0.82 at recall 0.4 on Aracati, so the corrected reference values are right.
- Check A3 was fixed from a wrong value (0.853) before the first run. It is kept as it was, and the demo prints `FAIL`. This FAIL comes from our reading of the figure, not from the authors' code: against the visible curve the difference is +0.026.
- The result stays `partial` for another reason: the Aracati place recognition misses the paper's curve (0.677 against 0.821 at recall 0.4), with keyframe spacing and polar images chosen by us, and KRISO is private. The SLAM comparison is with the README, not with the paper.
