#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""compare_straight.py STRAIGHT CHAINED --frames N

An uninterrupted WRF run's history file STRAIGHT (e.g. kaggle_straight.sh's real*4 48 h) against the chained
reference's merged history file CHAINED (stage C's base_LR7R4/wrfout_d01_<start>): STRAIGHT has exactly N frames,
the same model fields as CHAINED, and each of its frames is in CHAINED and byte-identical in every variable (the
checks of assemble.py --check). Prints one line per failure and COMPARE OK / COMPARE FAILED; exit 0 / 1."""
import argparse
import os
import sys

import netCDF4

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from assemble import fields, frame_vars, same_frame, times  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("straight")
    ap.add_argument("chained")
    ap.add_argument("--frames", type=int, required=True)
    a = ap.parse_args(argv)
    bad = []
    with netCDF4.Dataset(a.straight) as S, netCDF4.Dataset(a.chained) as C:
        S.set_auto_maskandscale(False)
        C.set_auto_maskandscale(False)
        st, ct, names = times(S), times(C), frame_vars(S)
        if len(st) != a.frames:
            bad.append(f"{a.straight}: {len(st)} frames, {a.frames} due")
        if fields(S) != fields(C) or not fields(S):
            bad.append(f"model fields differ: {sorted(fields(S) ^ fields(C))[:8]}")
        for j, x in enumerate(st):
            if x not in ct:
                bad.append(f"{x}: not in {a.chained}")
                continue
            d = same_frame(S, j, C, ct.index(x), names)
            if d:
                bad.append(f"{x}: DIFFERS {' '.join(d[:20])}")
    for b in bad:
        print("FAIL " + b)
    print(f"COMPARE {'FAILED' if bad else 'OK'}: {len(st)} frames of {a.straight}, {len(names)} variables")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
