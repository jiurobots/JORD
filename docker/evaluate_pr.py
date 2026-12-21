#!/usr/bin/env python3
"""Precision/recall and max F1 of jm_lcd result files, using the authors' scripts/PRLine.py.

Usage: evaluate_pr.py <loop_gt.txt> <name>=<result.txt> [...]
A name ending in "-" (e.g. BoW3D-) marks a score where larger is better (BoW3D writes the
number of matched keypoints); its scores are negated before PRLine's "distance <= thr" sweep.
Prints one line per result: name, frames, queries with a true revisit, max F1,
recall at 100 % precision.
"""
import contextlib
import importlib
import io
import os
import sys

SCRIPTS = os.environ.get("JORD_SCRIPTS", "/opt/jord/Place_Recognition_Frame/scripts")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.path.insert(0, SCRIPTS)
PRLine = importlib.import_module("PRLine")


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    gt = PRLine.read_gt(sys.argv[1])
    for spec in sys.argv[2:]:
        name, path = spec.split("=", 1)
        result = PRLine.read_result(path)
        if name.endswith("-"):
            name = name[:-1]
            result = [(a, b, -d) for a, b, d in result]
        with contextlib.redirect_stdout(io.StringIO()):
            pr = PRLine.calculate_PR(result, gt)
        f1 = max((2 * p * r / (p + r) for p, r in pr if p + r > 0), default=0.0)
        r100 = max((r for p, r in pr if p >= 1.0), default=0.0)
        print(f"[eval] {name:6s} frames={len(result)} revisit_queries={len(gt)} "
              f"maxF1={f1:.3f} recall@100%P={r100:.3f}", flush=True)


if __name__ == "__main__":
    main()
