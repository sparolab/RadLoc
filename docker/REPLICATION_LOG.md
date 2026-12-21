---
venue: IROS
year: 2026
repo: sparolab__RadLoc
url: https://github.com/sparolab/RadLoc
commit: a4aa91b
paper: "RadLoc: Radar-based 3-DoF Global Localization via Fast, Robust, and Lightweight Spatial Descriptor Across Diverse Environmental Scenarios"
languages: C++, Python
ros: none (demo); upstream SLAM nodes target ROS 1 Noetic and ROS 2 Humble
upstream_docker: "docker/Dockerfile.ros2 and docker/Dockerfile.ros1 present, not built: hard-coded -j8 (GTSAM) and nproc-based colcon/cmake jobs exceed the 3-job limit, and their SLAM targets MulRan (registration required)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/eval_recall.py, docker/demo/register_pairs.cpp, docker/demo/fetch_boreas.py
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded Boreas boreas-2021-01-19-15-08 polar radar scans + applanix/radar_poses.csv (3,780 scans, 1.34 GB, public S3, no login)
demo: ctest + pytest (incl. C++/Python parity) + phase-correlation self-test, then single-session Recall@1 at 10 m / 20 m on Boreas 21-01-19 (Table II) and phase-correlation registration of the retrieved loops against ground truth
run_command: python3 docker/demo/fetch_boreas.py <data> && docker build -f docker/Dockerfile.demo -t radloc:demo . && docker run --rm -v <data>/boreas-2021-01-19-15-08:/data/boreas-2021-01-19-15-08:ro radloc:demo
result: partial
result_detail: "Boreas 21-01-19 (3,780 scans, full sequence): R@1 0.396 (10 m) / 0.450 (20 m) vs Table II 0.454 / 0.499 with a 100-scan exclusion window: 10 m outside the pre-set +-0.05 (FAIL), 20 m inside; strongly window-dependent (50 scans: 0.439 / 0.490; 200: 0.354 / 0.410), paper does not state its window; ctest 1/1, pytest 5 passed 6 skipped (MulRan archive), phase-corr self-test 14/14; registration of 778 retrieved loops 61.7 % within 5 m / 10 deg (no Boreas number in the paper)"
fixes: Ubuntu 22.04 pip 22.0 built the package as UNKNOWN, upgraded pip>=23 (as upstream does); own Recall@1 evaluator (none in the repo); own pair-registration tool on radloc::registerScans; Boreas fetcher (polar scans only); no upstream file changed
image_size: 1.67 GB
build_minutes: 2
work_minutes: 90
date: "2026-12-21"
---

## Summary

RadLoc describes a spinning-radar polar scan by 40 floats (mean return per 84-bin range band over all
azimuths, after a 1-D CA-CFAR), retrieves places with a k-d tree over the first K = 20 range-weighted
bands followed by a full-descriptor re-ranking, and registers loops (x, y, yaw) by phase correlation.
The repository ships a header-only C++ core, a Python twin (`pip install radloc`), and SLAM nodes for
ROS 1 / ROS 2 that are evaluated on MulRan (registration required, so not used here).

I built a small CPU image (no ROS) with the core and the Python package, ran the repository's tests,
and wrote an evaluator for the paper's single-session Recall@1 (Table II) on the Boreas sequence
21-01-19, which is publicly downloadable. On the full sequence RadLoc reaches R@1 0.396 (10 m) and
0.450 (20 m) against the paper's 0.454 and 0.499: the 20 m value is within the pre-set ±0.05, the
10 m value is not (|diff| 0.058), so the demo prints `FAIL`. The paper does not state its query
exclusion window, and the result depends strongly on it (50 scans: 0.439 / 0.490; 200 scans:
0.354 / 0.410). Result: **partial**.

## Repository

- `cpp/include/radloc/{descriptor,retrieval,phase_corr,polar_image}.hpp`: header-only core (OpenCV only);
  `cpp/tests/test_radloc.cpp` (ctest); `cpp/tools/` validation tools (`test_phase_corr`, `describe`, ...).
- `python/radloc/`: the same in Python, CLI `radloc describe|loops`; `python/tests/` (archive tests need the
  authors' MulRan copy under `/storage/Datasets/ReFeree`, so they skip).
- `applications/slam/` Yeti radar odometry + iSAM2 with RadLoc loops (ROS 1/2), `applications/multi-session-slam/`.
- `docker/Dockerfile.ros2`, `docker/Dockerfile.ros1`, `docker/docker-compose.yml`: upstream images
  (ROS, PCL, GTSAM 4.2 from source) for the SLAM; datasets mounted from lab paths.
- No script that computes the paper's Recall@1, AUC or F1 is included; `radloc loops` lists loop candidates only.

## Steps

1. **Paper.** arXiv 2607.08115 v2. Datasets: Oxford Radar RobotCar,
   OORD, MulRan, Boreas, Hercules. Of these only Boreas is downloadable without registration (public S3
   bucket `boreas`). Target: Table II, Boreas 21-01-19, R@1 (10 m) = 0.454, R@1 (20 m) = 0.499
   (21-01-26 is ambiguous: two Boreas sequences that day; 21-04-29: 0.464 / 0.490, not run).
   Table IV (3-DoF pose estimation) is on Hercules (not downloadable without a form); the SLAM figure
   (Fig. 7) is on MulRan KAIST 03. Neither was run.
2. **Pass criterion, written before the full-sequence run:** R@1 at 10 m and at 20 m each within ±0.05
   of Table II on boreas-2021-01-19-15-08, with this protocol (the paper gives none): scans in time order;
   query *i* searches a `radloc.PlaceDatabase` (defaults: coarse_dims 20 = the paper's K, top_k 10) that
   holds scans 0 .. i−101 (exclusion window of 100 scans = 25 s at 4 Hz, the `--exclude` default of
   `radloc loops`); a query counts as a revisit at *r* if any database scan lies within *r* m (GT:
   `applanix/radar_poses.csv`); R@1 = revisits whose top-1 lies within *r* / revisits. A second variant
   (`cli`) reproduces `radloc loops` exactly (all scans inserted, `query(limit=i-100)` drops recent scans
   from the coarse top-10 afterwards) and is reported only.
3. **Upstream Docker.** `Dockerfile.ros2` builds GTSAM with `-j8` and `entrypoint.sh` uses up to 8 jobs
   and `--parallel-workers 4`; the 3-job limit of our build host rules out building it unchanged, and the SLAM it
   serves needs MulRan. Not built; my image is `docker/Dockerfile.demo` (Ubuntu 22.04, apt OpenCV /
   NumPy / SciPy / pytest, `cmake --build -j3`).
4. **Build 1.** `pip install --no-deps /radloc` succeeded but installed a package named `UNKNOWN`
   (`Building wheels for collected packages: UNKNOWN`; then `ModuleNotFoundError: No module named 'radloc'`):
   Ubuntu 22.04's pip 22.0 does not read the PEP 621 metadata here. Fix: `pip install -U "pip>=23"` first,
   as upstream `Dockerfile.ros2` does; the build now prints `radloc 2.0.0`.
5. **Unit tests** (no data): ctest 1/1 passed; pytest 5 passed, 6 skipped (all six are the MulRan
   archive tests; the C++/Python parity test ran and passed) (run without data).
6. **Data.** First download attempt (curl, 8 parallel) was latency-bound; replaced by
   `docker/demo/fetch_boreas.py` (S3 listing, threaded, size-checked, resumable). Its first version also
   pulled `radar/cart/` and `radar/mask/` (Cartesian renderings, 2 × 3,780 files); fixed to polar scans
   only, the extra folders deleted. Final data: 3,780 polar PNGs (400 × 3371, Oxford layout) + radar
   poses, 1.34 GB.
7. **Smoke run** on a partial download (2,119 scans) to check the plumbing; no paper comparison
   (not the full sequence). Not counted.
8. **Run 1** (full sequence): R@1 0.396 / 0.450 → `FAIL` at 10 m. The registration
   scoring in this run picked the GT sign convention by searching 16 axis/sign variants (median error
   2.54 m, 54.6 % success); I replaced that search by the physical conversion (Boreas radar frame has
   roll = π, so y and yaw flip; `registerScans` returns the target→source transform, as
   `cpp/tools/test_phase_corr.cpp` builds its cases, so the GT is inverted). This changes only the
   registration numbers, not Recall@1.
9. **Run 2** (same image after that change): identical Recall@1 (deterministic), registration
   61.7 % success over 778 loops.
10. **Diagnostics (after the FAIL, criterion unchanged):** exclusion window 50 / 200 / 400 scans
    (environment variable `RADLOC_EXCLUDE`). 9.5 % of the scans are stationary (< 0.5 m/s), so short windows
    admit trivial revisits at traffic stops.

Containers ran on CPU only (3 CPUs, no GPU), one at a time; all builds with at most 3 jobs (`-j3`).

## Result

Run 2, end of the output:

```
[demo] boreas-2021-01-19-15-08: 3780 scans with poses, path 7947 m
[demo] descriptors: 3780 x 40 range bands
[demo] delayed  R@1 (10 m): 0.396  (622/1572 revisits)
[demo] delayed  R@1 (20 m): 0.450  (778/1728 revisits)
[demo] cli      R@1 (10 m): 0.337  (530/1572 revisits)
[demo] cli      R@1 (20 m): 0.360  (622/1728 revisits)
[demo] registration of 778 retrieved loops (top-1 within 20 m): success (5 m, 10 deg) 61.7 %, RTE 1.001 m, RRE 1.04 deg (mean over successes); median errors 1.32 m / 1.07 deg; pairs within 10 m: 622, success 67.8 %
[demo] R@1 (10 m): ours 0.396, paper (Table II) 0.454, |diff| 0.058 > 0.05
[demo] R@1 (20 m): ours 0.450, paper (Table II) 0.499, |diff| 0.049 <= 0.05
[demo] outputs in /out
[demo] Recall@1 check: FAIL
[demo] RESULT: FAIL
```

Earlier in the same log: ctest 1/1 passed, pytest `5 passed, 6 skipped`, `test_phase_corr` on the first
Boreas scan `0 / 14 cases outside (2 m, 3 deg)` (line 33).

| Boreas 21-01-19, R@1 | 10 m | 20 m | source |
| --- | --- | --- | --- |
| Paper, RadLoc | 0.454 | 0.499 | Table II |
| Paper, next best (ReFeree) | 0.392 | 0.443 | Table II |
| Ours, exclusion 100 scans (criterion) | **0.396** | **0.450** | runs 1 and 2 |
| Ours, exclusion 50 scans | 0.439 | 0.490 | diagnostic |
| Ours, exclusion 200 scans | 0.354 | 0.410 | diagnostic |
| Ours, exclusion 400 scans | 0.355 | 0.410 | diagnostic |
| Ours, `radloc loops` semantics, 100 scans | 0.337 | 0.360 | run 2 |

Registration (no Boreas number in the paper; Table IV is Hercules: 99.2–100 % success, RTE 0.37–0.88 m,
RRE 0.9–3.6°): 778 retrieved loops with top-1 within 20 m, 61.7 % within 5 m / 10°, mean RTE 1.00 m and
RRE 1.04° over the successes; 97 % success for pairs closer than 2 m, 37 % for 10–20 m (binned from
run 2's `registration.txt`, written to `RADLOC_OUT`). 608 of the 778 loops are reverse-direction (≈180°).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/sparolab__RadLoc.git
cd sparolab__RadLoc
python3 docker/demo/fetch_boreas.py <data>          # 3,781 files, 1.3 GB, public, no login
docker build -f docker/Dockerfile.demo -t radloc:demo .
docker run --rm \
  -v <data>/boreas-2021-01-19-15-08:/data/boreas-2021-01-19-15-08:ro radloc:demo
# other windows: add -e RADLOC_EXCLUDE=50 ; keep outputs: -v <out>:/out -e RADLOC_OUT=/out
```

About 2.5 min on 3 CPUs. Without the data mount only the unit tests run.

## Limitations / notes

- The evaluation protocol is mine: the paper gives no exclusion window, no rule for queries without a
  true revisit, and no evaluation script. With a 50-scan window both values fall within 0.015 of Table II,
  but that window was found after the failure and is not used for the verdict.
- `radloc loops` semantics (`query(limit=...)` filters recent scans out of the coarse top-10 after the
  k-d tree search) give lower recall (0.337 / 0.360) because recent scans often fill the shortlist. Is that
  intended for the CLI? Not confirmed.
- Only one of the 15 sequences of Table II was run. Tables III/IV, the SLAM (Fig. 7, README's 5.4 m ATE on
  KAIST 03) and multi-session results use MulRan, Oxford, OORD or Hercules, all behind registration
  forms or licences here, and were not attempted.
- Registration uses `toCartesianPoints(scan, 0.0596, 60, 11)` as in `cpp/tools/test_phase_corr.cpp`, not
  the odometry feature clouds the SLAM uses, so its success rate is not the paper's pipeline.
- The comment on `Transform2D` in `cpp/include/radloc/phase_corr.hpp` says it is the pose of the source in
  the target frame; the self-test and the Boreas ground truth both fit the inverse (target→source
  transform). Whether this matters in the SLAM's between factor was not checked.
- No upstream file was modified. The data (`boreas-2021-01-19-15-08`, 1.3 GB) is not part of the repository.

## Reviewer note (2026-12-21)

Checked: runs 1 and 2 give R@1 0.396 (10 m, 622/1572) and 0.450 (20 m, 778/1728) against Table II's 0.454 / 0.499, with `RESULT: FAIL` (10 m off by 0.058 > 0.05). The diagnostics with exclusion windows of 50 / 200 / 400 scans, run after the failure and not counted, give 0.490 / 0.410 / 0.410 at 20 m (0.439 / 0.354 / 0.355 at 10 m). The registration figure changed between runs because of the convention fix: 54.6 % (run 1, sign convention picked by search) and 61.7 % (run 2, physical conversion); only the run 2 figure is meaningful, and the paper gives none for Boreas.

The result stays `partial`: one Table II sequence (the only one downloadable without registration) was run with the agent's own Recall@1 evaluator and an exclusion window the paper does not state; Recall@1 depends strongly on that window, and the 10 m value misses the pre-set tolerance at the 100-scan default. Tables III–IV and the SLAM / multi-session results were not run.
