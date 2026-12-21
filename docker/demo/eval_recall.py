"""Single-session Recall@1 of RadLoc on a Boreas sequence (paper, Table II),
then 3-DoF phase-correlation registration of the retrieved loops.

    python3 eval_recall.py <sequence_dir> [--exclude 100] [--every 1] [--tol 0.05]

<sequence_dir> holds ``radar/<timestamp>.png`` and ``applanix/radar_poses.csv``
(the Boreas layout). Protocol (the paper does not state its own):

* scans are visited in time order; query ``i`` searches a database that holds
  scans ``0 .. i - exclude - 1`` (the ``exclude`` most recent scans are never
  searched, 100 scans = 25 s at 4 Hz);
* the query is a *revisit* at threshold ``r`` if any database scan lies within
  ``r`` metres of it (ground truth: ``radar_poses.csv``);
* Recall@1 at ``r`` = revisits whose top-1 match lies within ``r`` / revisits.

Two retrieval variants are reported. ``delayed`` (primary) inserts scan
``i - exclude`` into ``radloc.PlaceDatabase`` just before query ``i`` and calls
``query()``. ``cli`` reproduces ``radloc loops`` (python/radloc/cli.py): every
scan is in the database and ``query(limit=i - exclude)`` drops the recent
scans from the coarse top-k afterwards.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import tempfile
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import radloc

PAPER = {"boreas-2021-01-19-15-08": {10: 0.454, 20: 0.499},
         "boreas-2021-01-26-11-22": {10: 0.597, 20: 0.605},
         "boreas-2021-04-29-15-55": {10: 0.464, 20: 0.490}}


def load_poses(seq: Path) -> dict[int, tuple[float, float, float]]:
    poses = {}
    with open(seq / "applanix" / "radar_poses.csv") as f:
        for row in csv.DictReader(f):
            poses[int(row["GPSTime"])] = (float(row["easting"]), float(row["northing"]), float(row["heading"]))
    return poses


def recall(queries, xy, exclude, radius):
    """queries: list of (i, top1 index or None). Returns (R@1, revisits, hits)."""
    tree = cKDTree(xy)
    revisits = hits = 0
    for i, j in queries:
        near = tree.query_ball_point(xy[i], radius)
        if not any(k < i - exclude for k in near):
            continue
        revisits += 1
        if j is not None and np.linalg.norm(xy[i] - xy[j]) < radius:
            hits += 1
    return (hits / revisits if revisits else float("nan")), revisits, hits


def retrieve_delayed(D, exclude):
    db = radloc.PlaceDatabase()
    out = []
    for i in range(len(D)):
        if i > exclude:
            db.add(D[i - exclude - 1])
            m = db.query(D[i])
            out.append((i, m[0][0] if m else None))
    return out


def retrieve_cli(D, exclude):
    db = radloc.PlaceDatabase()
    out = []
    for i, d in enumerate(D):
        if i > exclude:
            m = db.query(d, limit=i - exclude)
            out.append((i, m[0][0] if m else None))
        db.add(d)
    return out


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def registration(pairs, images, poses_arr, out_dir):
    """Phase-correlation registration of (target j, source i) pairs, scored
    against the ground-truth relative pose (success: 5 m and 10 deg, as in the
    paper's Table IV).

    Ground truth: the Boreas radar frame has roll = pi (z down), so a planar
    pose (easting, northing, heading) becomes x, -y, -yaw in the image plane.
    ``radloc::registerScans`` returns the transform that maps target points
    onto source points (cpp/tools/test_phase_corr.cpp builds its cases that
    way), i.e. the inverse of the source pose in the target frame; the ground
    truth is inverted to match.
    """
    lines = "".join(f"{images[j]} {images[i]}\n" for i, j in pairs)
    res = subprocess.run(["radloc_register_pairs", "0.0596", "60"], input=lines,
                         capture_output=True, text=True, check=True)
    est = np.array([[float(v) for v in ln.split()] for ln in res.stdout.splitlines()])
    gt = []
    for i, j in pairs:
        (et, nt, ht), (es, ns, hs) = poses_arr[j], poses_arr[i]
        dx, dy = es - et, ns - nt
        c, s = np.cos(ht), np.sin(ht)
        # source pose in the target frame, then the y flip of the radar frame
        x, y, th = c * dx + s * dy, -(-s * dx + c * dy), -wrap(hs - ht)
        # inverse: target-to-source transform
        c, s = np.cos(th), np.sin(th)
        gt.append((-(c * x + s * y), -(-s * x + c * y), -th))
    gt = np.array(gt)
    et = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    er = np.degrees(np.abs(wrap(est[:, 2] - gt[:, 2])))
    ok = (et < 5.0) & (er < 10.0)
    dist = np.array([np.hypot(*(poses_arr[i][:2] - poses_arr[j][:2])) for i, j in pairs])
    near = dist < 10.0
    np.savetxt(Path(out_dir) / "registration.txt",
               np.column_stack([np.array(pairs), est, gt, et, er]),
               fmt="%d %d %.4f %.4f %.5f %.4f %.4f %.4f %.5f %.4f %.3f",
               header="query match est_x est_y est_th response gt_x gt_y gt_th err_t_m err_r_deg")
    return dict(pairs=len(pairs), success_rate=float(ok.mean()),
                rte_mean_success=float(et[ok].mean()) if ok.any() else float("nan"),
                rre_mean_success=float(er[ok].mean()) if ok.any() else float("nan"),
                rte_median=float(np.median(et)), rre_median=float(np.median(er)),
                pairs_within_10m=int(near.sum()),
                success_rate_within_10m=float(ok[near].mean()) if near.any() else float("nan"))


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("seq")
    p.add_argument("--exclude", type=int, default=int(os.environ.get("RADLOC_EXCLUDE", 100)))
    p.add_argument("--every", type=int, default=int(os.environ.get("RADLOC_EVERY", 1)))
    p.add_argument("--tol", type=float, default=float(os.environ.get("RADLOC_TOL", 0.05)))
    p.add_argument("--workers", type=int, default=int(os.environ.get("RADLOC_WORKERS", 3)))
    p.add_argument("--max-pairs", type=int, default=int(os.environ.get("RADLOC_MAX_PAIRS", 1000)))
    p.add_argument("--out", default=os.environ.get("RADLOC_OUT") or tempfile.mkdtemp(prefix="radloc_"))
    a = p.parse_args()

    seq = Path(a.seq)
    name = seq.resolve().name
    poses = load_poses(seq)
    images = sorted(str(x) for x in (seq / "radar").glob("*.png") if int(x.stem) in poses)[:: a.every]
    pose_arr = np.array([poses[int(Path(x).stem)] for x in images])
    xy = pose_arr[:, :2]
    print(f"[demo] {name}: {len(images)} scans with poses, path {np.linalg.norm(np.diff(xy, axis=0), axis=1).sum():.0f} m",
          flush=True)

    with Pool(a.workers) as pool:
        D = np.array(pool.map(radloc.compute_descriptor, images, chunksize=32))
    Path(a.out).mkdir(parents=True, exist_ok=True)
    np.save(Path(a.out) / "descriptors.npy", D)
    print(f"[demo] descriptors: {D.shape[0]} x {D.shape[1]} range bands", flush=True)

    summary = {"sequence": name, "scans": len(images), "exclude": a.exclude, "every": a.every}
    variants = {"delayed": retrieve_delayed(D, a.exclude), "cli": retrieve_cli(D, a.exclude)}
    for v, queries in variants.items():
        for r in (10, 20):
            rec, rev, hits = recall(queries, xy, a.exclude, r)
            summary[f"{v}_R@1_{r}m"] = rec
            print(f"[demo] {v:8s} R@1 ({r} m): {rec:.3f}  ({hits}/{rev} revisits)", flush=True)

    queries = variants["delayed"]
    pairs = [(i, j) for i, j in queries if j is not None and np.linalg.norm(xy[i] - xy[j]) < 20.0]
    if len(pairs) > a.max_pairs:
        pairs = [pairs[k] for k in np.linspace(0, len(pairs) - 1, a.max_pairs).astype(int)]
    if pairs:
        reg = registration(pairs, images, pose_arr, a.out)
        summary["registration"] = reg
        print(f"[demo] registration of {reg['pairs']} retrieved loops (top-1 within 20 m): "
              f"success (5 m, 10 deg) {100 * reg['success_rate']:.1f} %, RTE {reg['rte_mean_success']:.3f} m, "
              f"RRE {reg['rre_mean_success']:.2f} deg (mean over successes); median errors "
              f"{reg['rte_median']:.2f} m / {reg['rre_median']:.2f} deg; pairs within 10 m: "
              f"{reg['pairs_within_10m']}, success {100 * reg['success_rate_within_10m']:.1f} %", flush=True)

    ok = True
    paper = PAPER.get(name)
    if paper and a.every == 1:
        for r in (10, 20):
            ours = summary[f"delayed_R@1_{r}m"]
            good = abs(ours - paper[r]) <= a.tol
            ok &= good
            print(f"[demo] R@1 ({r} m): ours {ours:.3f}, paper (Table II) {paper[r]:.3f}, "
                  f"|diff| {abs(ours - paper[r]):.3f} {'<=' if good else '>'} {a.tol}", flush=True)
    else:
        print("[demo] no paper value for this sequence / subsampling; Recall@1 not checked")
    (Path(a.out) / "summary.json").write_text(json.dumps(summary, indent=2))
    print(f"[demo] outputs in {a.out}")
    print(f"[demo] Recall@1 check: {'PASS' if ok else 'FAIL'}")
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
