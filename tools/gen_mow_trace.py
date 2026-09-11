#!/usr/bin/env python3
"""Generates one mowing acceptance scenario: a surveyed boundary polygon
(config/polygon.txt format, see include/polygon_io.hpp) and a boustrophedon
mission-plan trace (include/mow_trace.hpp's CSV format) covering it, with an
optional named defect deliberately constructed to violate exactly one of
REQ-MOW-01..04 (see include/mow_requirements.hpp), so an acceptance-test
driver can assert the mowing bench holds it and names the correct
requirement. Kept a plain script (no external dependencies), matching this
repo's existing tools/gen_trace.py convention of "Python writes, C++ only
reads".
"""
from __future__ import annotations

import argparse


def write_polygon(path: str, width_m: float, height_m: float) -> None:
    verts = [(0.0, 0.0), (width_m, 0.0), (width_m, height_m), (0.0, height_m)]
    with open(path, "w") as f:
        f.write(f"{len(verts)}\n")
        for x, y in verts:
            f.write(f"{x} {y}\n")


def pass_centers(width_m: float, deck_width_m: float, spacing_m: float) -> list[float]:
    """Pass centers covering [0, width_m] left to right. Stops adding a
    regularly spaced pass once its own right edge would overshoot width_m
    (an earlier version instead stopped once a pass's *left* edge was still
    inside the field, which let the final regular pass's right edge overrun
    the boundary by up to spacing_m, a real bug this generator hit on its
    first run: every clean scenario's last pass then measured a false
    boundary excursion, see the README's Findings). A final pass flush with
    the right edge is appended to finish covering the strip the regular
    spacing left short.
    """
    centers = []
    x = deck_width_m / 2.0
    while x + deck_width_m / 2.0 <= width_m + 1e-9:
        centers.append(x)
        x += spacing_m
    last_x = width_m - deck_width_m / 2.0
    if not centers or last_x - centers[-1] > 1e-6:
        centers.append(last_x)
    return centers


def write_trace(path: str, width_m: float, height_m: float, deck_width_m: float,
                 spacing_m: float, tick_step_m: float, defect: str, speed_mps: float = 1.5) -> None:
    centers = pass_centers(width_m, deck_width_m, spacing_m)
    n_ticks_per_pass = int(round(height_m / tick_step_m))

    # Excursion defect: bias every pass center outward by a fixed amount, well
    # past the surveyed boundary's own edge, so the deck's outer edge is
    # consistently outside the polygon for the whole scenario (see README).
    excursion_bias_m = 0.35 if defect == "excursion" else 0.0

    # Coverage defect: truncate every other pass short by dropping its last
    # `coverage_drop_ticks` ticks, leaving isolated small uncovered patches
    # that lower the aggregate coverage fraction without creating one long
    # contiguous skip run (see README's Design deep-dive).
    coverage_drop_ticks = int(round(1.5 / tick_step_m)) if defect == "coverage" else 0

    # Skip-run defect: drop a band of forward-y ticks from every pass, at the
    # same tick-index range, creating one long contiguous uncovered raster
    # strip spanning the entire field width (see README). A first attempt at
    # dropping a single tick measured 0 skip run: a neighboring, un-dropped
    # tick's rectangle, floor/ceil-quantized to whole cells, bled into the
    # dropped tick's own raster row by exactly one cell (a floating-point
    # boundary artifact: e.g. 30 * 0.1 evaluates a hair above 3.0, and
    # ceil() of that rounds up an extra cell), silently re-covering the
    # single-tick gap. A 20-tick (2.0 m) band leaves a robust core several
    # cells wide even after that one-cell bleed on each edge.
    skip_band = range(n_ticks_per_pass // 2 - 10, n_ticks_per_pass // 2 + 10) if defect == "skip" else range(0)

    rows = []
    t_s = 0.0
    for pass_idx, x_center in enumerate(centers):
        x = x_center + excursion_bias_m
        drop_from = n_ticks_per_pass - coverage_drop_ticks if (coverage_drop_ticks and pass_idx % 2 == 1) else n_ticks_per_pass
        for tick_idx in range(n_ticks_per_pass):
            if tick_idx >= drop_from:
                continue
            if tick_idx in skip_band:
                continue
            y_lo = tick_idx * tick_step_m
            y_hi = y_lo + tick_step_m
            heading = 0.0 if pass_idx % 2 == 0 else 180.0
            rows.append((pass_idx, tick_idx, t_s, x, y_lo, y_hi, heading, speed_mps))
            t_s += tick_step_m / speed_mps

    with open(path, "w") as f:
        f.write("pass_idx,tick_idx,t_s,x_m,y_lo_m,y_hi_m,heading_deg,speed_mps\n")
        for r in rows:
            f.write(",".join(str(v) for v in r) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-polygon", required=True)
    ap.add_argument("--out-trace", required=True)
    ap.add_argument("--width-m", type=float, default=10.0)
    ap.add_argument("--height-m", type=float, default=6.0)
    ap.add_argument("--deck-width-m", type=float, default=0.6)
    # An interior pass overlaps EACH neighbor by (deck_width_m - spacing_m),
    # so its own overlap fraction is roughly 2*(deck_width_m - spacing_m) /
    # deck_width_m, not (deck_width_m - spacing_m) / deck_width_m (a factor
    # of 2 this generator's first version miscounted, single-sided; see the
    # README's Findings). 0.56 keeps interior overlap at 2*0.04/0.6 ~ 13.3%,
    # comfortably under the 30% acceptance threshold.
    ap.add_argument("--spacing-m", type=float, default=0.56)
    ap.add_argument("--tick-step-m", type=float, default=0.1)
    ap.add_argument("--defect", choices=["none", "coverage", "overlap", "skip", "excursion"], default="none")
    args = ap.parse_args()

    spacing_m = 0.20 if args.defect == "overlap" else args.spacing_m

    write_polygon(args.out_polygon, args.width_m, args.height_m)
    write_trace(args.out_trace, args.width_m, args.height_m, args.deck_width_m,
                spacing_m, args.tick_step_m, args.defect)


if __name__ == "__main__":
    main()
