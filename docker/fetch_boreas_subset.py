#!/usr/bin/env python3
"""Build a JORD-layout substitute sequence from the public Boreas dataset.

The JORD point clouds are only on Baidu Netdisk (login needed), so this script makes a
sequence with the same on-disk layout from Boreas sequence boreas-2020-11-26-13-58
(public S3 bucket, no account needed):

  <out>/jord_pcd/<seq>/000000.pcd ...   binary PCD, fields x y z intensity
  <out>/jord_gt/tum_<seq>.txt           "index x y z" per frame (Applanix ground truth)
  <out>/jord_gt/lcd_gt_<seq>.txt        loop ground truth as in scripts/JORD_getLoopGT.cpp
                                        (all frames within 4 m in the x-y plane)

Frames are keyframes every 3 m of travel, keyframes [0, 300) and [1850, end) of the
sequence: the drive returns to the start area at the end, and these two parts hold
most of its revisits. Each 128-ring Velodyne Alpha Prime scan is reduced to the 16 rings
closest to the VLP-16 elevations (-15..15 deg, 2 deg apart; JORD uses a VLP-16) and
cropped to 100 m.

Usage: fetch_boreas_subset.py <out_dir> [seq_name]
"""
import concurrent.futures
import os
import sys
import urllib.request

import numpy as np

BUCKET = "https://boreas.s3.amazonaws.com/"
SEQUENCE = "boreas-2020-11-26-13-58"
SPACING_M = 3.0
SEGMENTS = ((0, 300), (1850, None))
GT_RADIUS_M = 4.0
MAX_RANGE_M = 100.0
VLP16_ELEVATIONS = np.arange(-15.0, 16.0, 2.0)


def fetch(url, retries=5):
    for attempt in range(retries):
        try:
            with urllib.request.urlopen(url, timeout=120) as resp:  # nosec B310 - fixed https URL
                return resp.read()
        except OSError:
            if attempt == retries - 1:
                raise
    return b""


def select_keyframes(poses):
    xy = poses[:, 1:3]
    keyframes = [0]
    for i in range(1, len(xy)):
        if np.linalg.norm(xy[i] - xy[keyframes[-1]]) >= SPACING_M:
            keyframes.append(i)
    chosen = []
    for start, stop in SEGMENTS:
        chosen.extend(keyframes[start:stop])
    return chosen


def ring_elevations(points):
    rng = np.linalg.norm(points[:, :2], axis=1)
    elev = np.degrees(np.arctan2(points[:, 2], np.maximum(rng, 1e-6)))
    rings = points[:, 4].astype(int)
    return {r: float(np.median(elev[rings == r])) for r in np.unique(rings)}


def choose_rings(elevations):
    chosen = set()
    for target in VLP16_ELEVATIONS:
        best = min((r for r in elevations if r not in chosen),
                   key=lambda r: abs(elevations[r] - target))
        chosen.add(best)
    return np.array(sorted(chosen))


def write_pcd(path, xyzi):
    xyzi = np.ascontiguousarray(xyzi, dtype=np.float32)
    n = len(xyzi)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
    )
    tmp = path + ".part"
    with open(tmp, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(xyzi.tobytes())
    os.replace(tmp, path)


def load_scan(stamp):
    raw = fetch(f"{BUCKET}{SEQUENCE}/lidar/{stamp}.bin")
    return np.frombuffer(raw, dtype=np.float32).reshape(-1, 6)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out_dir = sys.argv[1]
    seq = sys.argv[2] if len(sys.argv) > 2 else "01"
    pcd_dir = os.path.join(out_dir, "jord_pcd", seq)
    gt_dir = os.path.join(out_dir, "jord_gt")
    os.makedirs(pcd_dir, exist_ok=True)
    os.makedirs(gt_dir, exist_ok=True)

    text = fetch(f"{BUCKET}{SEQUENCE}/applanix/lidar_poses.csv").decode()
    poses = np.array([[float(v) for v in line.split(",")]
                      for line in text.splitlines()[1:] if line.strip()])
    chosen = select_keyframes(poses)
    stamps = [str(int(poses[i, 0])) for i in chosen]
    print(f"[fetch] {len(poses)} scans, {len(chosen)} keyframes selected", flush=True)

    rings = choose_rings(ring_elevations(load_scan(stamps[0])))
    print(f"[fetch] rings kept: {rings.tolist()}", flush=True)

    def convert(k):
        path = os.path.join(pcd_dir, f"{k:06d}.pcd")
        if os.path.exists(path):
            return k
        pts = load_scan(stamps[k])
        keep = np.isin(pts[:, 4].astype(int), rings)
        keep &= np.linalg.norm(pts[:, :3], axis=1) <= MAX_RANGE_M
        write_pcd(path, pts[keep][:, :4])
        return k

    done = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=24) as pool:
        for _ in pool.map(convert, range(len(stamps))):
            done += 1
            if done % 50 == 0 or done == len(stamps):
                print(f"[fetch] {done}/{len(stamps)} scans", flush=True)

    xyz = poses[chosen, 1:4]
    with open(os.path.join(gt_dir, f"tum_{seq}.txt"), "w") as f:
        for k, (x, y, z) in enumerate(xyz):
            f.write(f"{k} {x:.4f} {y:.4f} {z:.4f}\n")
    d2 = ((xyz[:, None, :2] - xyz[None, :, :2]) ** 2).sum(axis=2)
    with open(os.path.join(gt_dir, f"lcd_gt_{seq}.txt"), "w") as f:
        for i in range(len(xyz)):
            js = [str(j) for j in np.nonzero(d2[i] <= GT_RADIUS_M ** 2)[0] if j != i]
            f.write(" ".join([str(i)] + js) + "\n")
    print(f"[fetch] wrote {pcd_dir} and {gt_dir}", flush=True)


if __name__ == "__main__":
    main()
