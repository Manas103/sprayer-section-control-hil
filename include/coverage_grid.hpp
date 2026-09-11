#pragma once
// A rasterized coverage-counting grid over a rectangular field, in inches.
//
// This is the "exact geometric coverage oracle" building block: rather than
// true polygon clipping/union, coverage is counted on a fine, documented
// grid (default 2 in cells in this project's oracle instantiation). A cell
// counts as "covered" if any part of a sprayed rectangle touched it, and
// "overlapped" if two or more sprayed rectangles touched it. The same class
// is reused, at a coarser resolution, as the section controller's own
// real-time coverage-tracking grid -- that is a legitimate reuse of the data
// structure, not a reuse of the *oracle*: the oracle instance that scores a
// run is always a separate object from the controller's own tracking grid,
// fed only from the true/measured trajectory and the actual (not commanded)
// valve state, and the controller never reads it back.
//
// Precision: a rectangle's true edges are quantized to the containing whole
// cells (any cell touched at all by the rectangle counts as touched by it).
// For a cell_in-inch grid this means the reported area is exact within one
// cell width along any rectangle edge, i.e. an absolute error bound of
// roughly (perimeter_in_cells * cell_in^2) on the union area. See the
// README for the measured cross-check against an independent Python
// reference oracle on a shared scenario, which quantifies this in practice
// rather than just bounding it in theory.

#include <cstdint>
#include <vector>
#include <algorithm>
#include <cmath>

namespace sprayer {

class CoverageGrid {
public:
    CoverageGrid(double width_in, double height_in, double cell_in)
        : width_in_(width_in), height_in_(height_in), cell_in_(cell_in),
          nx_(std::max(1, static_cast<int>(std::ceil(width_in / cell_in)))),
          ny_(std::max(1, static_cast<int>(std::ceil(height_in / cell_in)))),
          counts_(static_cast<size_t>(nx_) * static_cast<size_t>(ny_), 0) {}

    int nx() const { return nx_; }
    int ny() const { return ny_; }
    double cell_in() const { return cell_in_; }
    double width_in() const { return width_in_; }
    double height_in() const { return height_in_; }

    // Raw per-cell touch count (0..255), out-of-range clamped to 0 rather
    // than throwing. Additive accessor: unused by the sprayer profile's own
    // scoring path (which only ever asks for aggregate stats over a rect),
    // added for the mowing profile's per-cell interior-of-boundary masking,
    // where "unit" is meters rather than inches (this class does its own
    // arithmetic unit-agnostically; the sprayer profile just always calls
    // it in inches).
    uint8_t raw_count(int ix, int iy) const {
        if (ix < 0 || ix >= nx_ || iy < 0 || iy >= ny_) return 0;
        return counts_[static_cast<size_t>(iy) * static_cast<size_t>(nx_) + static_cast<size_t>(ix)];
    }

    // Mark [x_lo, x_hi) x [y_lo, y_hi) as sprayed once. Clipped to the grid
    // extents. Counts saturate at 255 (irrelevant here: no cell is ever
    // touched anywhere near that many times).
    void mark(double x_lo, double x_hi, double y_lo, double y_hi) {
        int ix0 = clamp_ix(static_cast<int>(std::floor(x_lo / cell_in_)));
        int ix1 = clamp_ix(static_cast<int>(std::ceil(x_hi / cell_in_)));
        int iy0 = clamp_iy(static_cast<int>(std::floor(y_lo / cell_in_)));
        int iy1 = clamp_iy(static_cast<int>(std::ceil(y_hi / cell_in_)));
        for (int iy = iy0; iy < iy1; ++iy) {
            size_t row = static_cast<size_t>(iy) * nx_;
            for (int ix = ix0; ix < ix1; ++ix) {
                uint8_t &c = counts_[row + ix];
                if (c < 255) ++c;
            }
        }
    }

    // Fraction of cells within [x_lo,x_hi) x [y_lo,y_hi) that have been
    // touched at least once (count >= 1). Used by the section controller's
    // own coarse grid to decide whether ground ahead is "already covered".
    double covered_fraction(double x_lo, double x_hi, double y_lo, double y_hi) const {
        int ix0 = clamp_ix(static_cast<int>(std::floor(x_lo / cell_in_)));
        int ix1 = clamp_ix(static_cast<int>(std::ceil(x_hi / cell_in_)));
        int iy0 = clamp_iy(static_cast<int>(std::floor(y_lo / cell_in_)));
        int iy1 = clamp_iy(static_cast<int>(std::ceil(y_hi / cell_in_)));
        long long total = static_cast<long long>(ix1 - ix0) * (iy1 - iy0);
        if (total <= 0) return 0.0;
        long long covered = 0;
        for (int iy = iy0; iy < iy1; ++iy) {
            size_t row = static_cast<size_t>(iy) * nx_;
            for (int ix = ix0; ix < ix1; ++ix) {
                if (counts_[row + ix] >= 1) ++covered;
            }
        }
        return static_cast<double>(covered) / static_cast<double>(total);
    }

    struct RectStats {
        uint64_t total_cells = 0;
        uint64_t zero_cells = 0;   // never sprayed
        uint64_t covered_cells = 0; // sprayed >= 1 time
        uint64_t multi_cells = 0;   // sprayed >= 2 times
    };

    RectStats stats_over(double x_lo, double x_hi, double y_lo, double y_hi) const {
        int ix0 = clamp_ix(static_cast<int>(std::floor(x_lo / cell_in_)));
        int ix1 = clamp_ix(static_cast<int>(std::ceil(x_hi / cell_in_)));
        int iy0 = clamp_iy(static_cast<int>(std::floor(y_lo / cell_in_)));
        int iy1 = clamp_iy(static_cast<int>(std::ceil(y_hi / cell_in_)));
        RectStats s;
        for (int iy = iy0; iy < iy1; ++iy) {
            size_t row = static_cast<size_t>(iy) * nx_;
            for (int ix = ix0; ix < ix1; ++ix) {
                uint8_t c = counts_[row + ix];
                ++s.total_cells;
                if (c == 0) ++s.zero_cells;
                else {
                    ++s.covered_cells;
                    if (c >= 2) ++s.multi_cells;
                }
            }
        }
        return s;
    }

    RectStats stats_full() const { return stats_over(0.0, width_in_, 0.0, height_in_); }

private:
    int clamp_ix(int ix) const { return std::min(std::max(ix, 0), nx_); }
    int clamp_iy(int iy) const { return std::min(std::max(iy, 0), ny_); }

    double width_in_, height_in_, cell_in_;
    int nx_, ny_;
    std::vector<uint8_t> counts_;
};

} // namespace sprayer
