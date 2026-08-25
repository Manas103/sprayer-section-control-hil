#!/usr/bin/env python3
"""Generates a synthetic GPS coverage trace for sprayer_bench.

40 parallel passes across a field, boom-width apart on nominal centers,
with small per-pass lateral jitter (Gaussian, seeded, standing in for real
RTK GPS / steering error) so the section controller's overlap-avoidance
logic has something non-trivial to do. Ground speed is fixed at 12 mph, the
same figure the sibling vision project's actuation budget is derived from.

Output columns match include/csv_utils.hpp's TraceRow exactly:
pass_idx,tick_idx,t_s,x_in,y_lo_in,y_hi_in,heading_deg,speed_ftps
"""
import argparse
import csv
import random

MPH_TO_FTPS = 5280.0 / 3600.0


def generate(n_passes, boom_width_ft, pass_length_ft, y_step_cells, oracle_cell_in, speed_mph,
             jitter_sigma_in, seed, out_path):
    # y_step_in is snapped to an exact multiple of oracle_cell_in on purpose.
    # A first version of this generator picked the per-tick forward step from
    # speed and a round dt_s (0.02s) with no relationship to the oracle's 2in
    # grid; a single-pass, zero-jitter, zero-delay isolation run then measured
    # 46.9% "overlap" on a straight, single, non-overlapping pass, which is
    # impossible if the oracle is scoring real double-spraying. Root cause:
    # consecutive ticks' y ranges were not multiples of the cell size, so
    # floor()/ceil() quantization in CoverageGrid.mark() made adjacent ticks'
    # rounded cell ranges share a boundary cell almost every tick, and that
    # shared cell got marked twice, once per neighboring tick, for a reason
    # that has nothing to do with the sections actually re-spraying ground.
    # Snapping the step to a whole number of cells removes the seam: each
    # tick's [floor(y_lo/cell), ceil(y_hi/cell)) touches exactly one new row
    # of cells with no boundary shared with its neighbor. See the README's
    # Findings section for the isolation test that pinned this down.
    rng = random.Random(seed)
    speed_ftps = speed_mph * MPH_TO_FTPS
    speed_inps = speed_ftps * 12.0
    boom_width_in = boom_width_ft * 12.0
    pass_length_in = pass_length_ft * 12.0
    y_step_in = y_step_cells * oracle_cell_in
    dt_s = y_step_in / speed_inps

    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pass_idx", "tick_idx", "t_s", "x_in", "y_lo_in", "y_hi_in", "heading_deg", "speed_ftps"])
        # overlap_margin_in is unused for pass spacing (passes tile at exactly
        # boom_width_in apart; see the README for why: shrinking the spacing
        # shrinks the true field width below what sprayer_bench assumes from
        # --n-passes/--boom-width-ft alone, and re-deriving that would need a
        # bench_main.cpp change). The controller's --threshold flag is the
        # real knob: real section-control systems shut a section off on a
        # small look-ahead overlap tolerance (a few percent), not once half
        # the section is already covered, which is what actually gives the
        # jitter here (a few inches against a 60in section) anything to
        # trigger on. See the README Findings section.
        for p in range(n_passes):
            nominal_x_in = boom_width_in * (p + 0.5)
            jitter_in = rng.gauss(0.0, jitter_sigma_in)
            x_in = nominal_x_in + jitter_in
            heading_deg = 0.0 if p % 2 == 0 else 180.0
            tick = 0
            y = 0.0
            while y < pass_length_in:
                y_lo = y
                y_hi = min(y + y_step_in, pass_length_in)
                t_s = tick * dt_s
                w.writerow([p, tick, f"{t_s:.4f}", f"{x_in:.4f}", f"{y_lo:.4f}", f"{y_hi:.4f}",
                            heading_deg, f"{speed_ftps:.6f}"])
                y = y_hi
                tick += 1
    return dt_s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n-passes", type=int, default=40)
    ap.add_argument("--boom-width-ft", type=float, default=120.0)
    ap.add_argument("--pass-length-ft", type=float, default=150.0)
    ap.add_argument("--y-step-cells", type=float, default=2.0,
                     help="per-tick forward step, in whole oracle grid cells (see gen_trace's Findings comment)")
    ap.add_argument("--oracle-cell-in", type=float, default=2.0, help="must match sprayer_bench's --oracle-cell-in")
    ap.add_argument("--speed-mph", type=float, default=12.0)
    ap.add_argument("--jitter-sigma-in", type=float, default=1.5)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", type=str, default="data/trace.csv")
    args = ap.parse_args()
    dt_s = generate(args.n_passes, args.boom_width_ft, args.pass_length_ft, args.y_step_cells,
                     args.oracle_cell_in, args.speed_mph, args.jitter_sigma_in, args.seed, args.out)
    print(f"wrote {args.out}, implied dt_s={dt_s:.6f}s (pass this to sprayer_bench --dt-s so delay-ms converts to the same tick count)")
