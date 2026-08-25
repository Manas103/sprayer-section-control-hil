#pragma once
// SectionController: the on/off decision logic for all 24 boom sections.
//
// This models the same thing real section-control systems (John Deere
// ExactApply/Section Control, Raven, etc.) do: as the boom passes over
// ground the machine has already sprayed on an earlier pass, turn the
// sections covering that ground off, so a following pass does not
// double-dose it. The controller keeps its own coverage-tracking grid,
// separate from (and coarser than, in this project's configuration than)
// the CoverageOracle used to score the run.
//
// Deliberate and important design point: the controller updates its
// tracking grid from the state it just *commanded*, not from the driver's
// delayed *actual* state. A real low-cost section controller has no spray
// -confirmation sensor on each nozzle; it assumes the valve responds
// instantly and believes the ground is covered the instant it commands a
// section on. That optimism is exactly what makes a slow valve costly: the
// controller's belief and the physical truth (which the independent
// CoverageOracle measures from the driver's real, delayed actual state)
// diverge whenever the valve is slower than the controller assumes. This
// project does not implement delay compensation; measuring what that
// omission costs is the point.

#include "boom_geometry.hpp"
#include "coverage_grid.hpp"

#include <array>

namespace sprayer {

class SectionController {
public:
    SectionController(double field_width_in, double field_height_in,
                       double control_cell_in, double threshold)
        : grid_(field_width_in, field_height_in, control_cell_in),
          threshold_(threshold), field_width_in_(field_width_in) {}

    // Decide commanded on/off for all sections given the boom's current
    // lateral center position and the forward slice [y_lo_in, y_hi_in) it
    // is about to spray this tick. A section is commanded ON unless its
    // footprint over that slice is already covered_fraction >= threshold
    // according to this controller's own tracking grid (built causally
    // from its own past commands only -- it cannot see the future).
    std::array<bool, N_SECTIONS> decide(double boom_center_x_in,
                                         double y_lo_in, double y_hi_in) const {
        std::array<bool, N_SECTIONS> commanded{};
        for (int i = 0; i < N_SECTIONS; ++i) {
            Bounds b = section_bounds_absolute(i, boom_center_x_in);
            if (b.hi_in <= 0.0 || b.lo_in >= field_width_in()) {
                commanded[static_cast<size_t>(i)] = false; // fully outside the field
                continue;
            }
            double covered = grid_.covered_fraction(b.lo_in, b.hi_in, y_lo_in, y_hi_in);
            commanded[static_cast<size_t>(i)] = covered < threshold_;
        }
        return commanded;
    }

    // Record this tick's *commanded* state into the controller's own
    // tracking grid (see class comment for why commanded, not actual).
    void record_commanded(double boom_center_x_in, double y_lo_in, double y_hi_in,
                           const std::array<bool, N_SECTIONS> &commanded) {
        for (int i = 0; i < N_SECTIONS; ++i) {
            if (!commanded[static_cast<size_t>(i)]) continue;
            Bounds b = section_bounds_absolute(i, boom_center_x_in);
            grid_.mark(b.lo_in, b.hi_in, y_lo_in, y_hi_in);
        }
    }

    double field_width_in() const { return field_width_in_; }
    const CoverageGrid &grid() const { return grid_; }
    double threshold() const { return threshold_; }

private:
    CoverageGrid grid_;
    double threshold_;
    double field_width_in_;
};

} // namespace sprayer
