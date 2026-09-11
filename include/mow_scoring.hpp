#pragma once
// Scoring logic shared by mow_bench_main.cpp and the mowing check suite:
// restricting the reused CoverageGrid oracle to boundary-interior cells, and
// computing the four metrics REQ-MOW-01..04 are checked against.
//
// CoverageGrid (coverage_grid.hpp) is unit-agnostic; the sprayer profile
// instantiates it in inches, this profile instantiates it in meters. Same
// class, same "count how many times a rectangle touched a raster cell"
// oracle concept, reused rather than re-implemented, exactly as the task's
// instructions ask.

#include "boundary_polygon.hpp"
#include "coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace mowing {

// Precomputes, once per scenario, which grid cells' centers fall inside the
// boundary polygon. grid_origin_{x,y}_m is the world-frame position of the
// grid's own (0,0) corner (the grid itself is always built with its own
// local origin at 0,0; the polygon is expressed in the same world frame the
// mission trace uses, so this offset is what maps one to the other).
inline std::vector<bool> build_interior_mask(const sprayer::CoverageGrid &grid, const BoundaryPolygon &poly,
                                              double grid_origin_x_m, double grid_origin_y_m) {
    int nx = grid.nx(), ny = grid.ny();
    double cell = grid.cell_in(); // meters, in this instantiation
    std::vector<bool> mask(static_cast<size_t>(nx) * static_cast<size_t>(ny), false);
    for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
            double cx = grid_origin_x_m + (ix + 0.5) * cell;
            double cy = grid_origin_y_m + (iy + 0.5) * cell;
            mask[static_cast<size_t>(iy) * static_cast<size_t>(nx) + static_cast<size_t>(ix)] =
                poly.contains(Point2{cx, cy});
        }
    }
    return mask;
}

struct CoverageStats {
    uint64_t interior_cells = 0;
    uint64_t zero_interior_cells = 0;
    uint64_t covered_interior_cells = 0;
    uint64_t multi_interior_cells = 0;
    double max_skip_run_m = 0.0;
};

// Scans the grid restricted to interior_mask, computing coverage/overlap
// counts and the longest contiguous run of never-touched interior cells
// within a single row (a whole missed pass, or a multi-pass skip strip;
// see mow_requirements.hpp's REQ-MOW-03 comment for why this is a distinct
// metric from the global coverage fraction). Exterior cells break a run
// without counting as either covered or skipped.
inline CoverageStats compute_coverage_stats(const sprayer::CoverageGrid &grid, const std::vector<bool> &interior_mask) {
    CoverageStats s;
    int nx = grid.nx(), ny = grid.ny();
    double cell = grid.cell_in(); // meters, in this instantiation
    int best_run_cells = 0;
    for (int iy = 0; iy < ny; ++iy) {
        int run = 0;
        for (int ix = 0; ix < nx; ++ix) {
            size_t idx = static_cast<size_t>(iy) * static_cast<size_t>(nx) + static_cast<size_t>(ix);
            if (!interior_mask[idx]) {
                run = 0;
                continue;
            }
            ++s.interior_cells;
            uint8_t c = grid.raw_count(ix, iy);
            if (c == 0) {
                ++s.zero_interior_cells;
                ++run;
                best_run_cells = std::max(best_run_cells, run);
            } else {
                ++s.covered_interior_cells;
                if (c >= 2) ++s.multi_interior_cells;
                run = 0;
            }
        }
    }
    s.max_skip_run_m = best_run_cells * cell;
    return s;
}

inline double coverage_fraction(const CoverageStats &s) {
    return s.interior_cells > 0 ? static_cast<double>(s.covered_interior_cells) / static_cast<double>(s.interior_cells)
                                : 0.0;
}

inline double overlap_fraction(const CoverageStats &s) {
    return s.covered_interior_cells > 0
               ? static_cast<double>(s.multi_interior_cells) / static_cast<double>(s.covered_interior_cells)
               : 0.0;
}

// Nearest-rank percentile over a copy of values (0 < p <= 1). Empty input
// returns 0.0.
inline double percentile(std::vector<double> values, double p) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    size_t rank = static_cast<size_t>(std::ceil(p * static_cast<double>(values.size())));
    if (rank == 0) rank = 1;
    if (rank > values.size()) rank = values.size();
    return values[rank - 1];
}

} // namespace mowing
