#pragma once
// Boom geometry: 24 sections across a 120 ft boom, 60 in (5 ft) per section.
//
// 120 ft * 12 in/ft = 1440 in total boom width.
// 1440 in / 24 sections = 60 in per section.
// 60 in / 20 in nozzle spacing = 3 nozzles per section (self-consistent with
// the sibling vision project's 20 in nozzle-spacing figure; stated here so
// the arithmetic is checkable, not asserted).

#include <array>
#include <stdexcept>

namespace sprayer {

constexpr int N_SECTIONS = 24;
constexpr double BOOM_WIDTH_FT = 120.0;
constexpr double BOOM_WIDTH_IN = BOOM_WIDTH_FT * 12.0;      // 1440 in
constexpr double SECTION_WIDTH_IN = BOOM_WIDTH_IN / N_SECTIONS; // 60 in
constexpr double NOZZLE_SPACING_IN = 20.0;
constexpr int NOZZLES_PER_SECTION = 3; // 60 in / 20 in

static_assert(N_SECTIONS * static_cast<int>(SECTION_WIDTH_IN) == static_cast<int>(BOOM_WIDTH_IN),
              "sections must tile the boom exactly");
static_assert(NOZZLES_PER_SECTION * static_cast<int>(NOZZLE_SPACING_IN) == static_cast<int>(SECTION_WIDTH_IN),
              "nozzle spacing must tile a section exactly");

struct Bounds {
    double lo_in;
    double hi_in; // exclusive
};

// Bounds of section `idx` (0-indexed, 0 = leftmost) relative to the boom's
// own left edge, i.e. independent of where the boom currently is in the
// field.
inline Bounds section_bounds_relative(int idx) {
    if (idx < 0 || idx >= N_SECTIONS) {
        throw std::out_of_range("section index out of range");
    }
    return Bounds{idx * SECTION_WIDTH_IN, (idx + 1) * SECTION_WIDTH_IN};
}

// Absolute field-frame bounds of section `idx` given the boom's center
// lateral position (in inches, field frame). The boom is centered on
// boom_center_x_in, so its left edge is boom_center_x_in - BOOM_WIDTH_IN/2.
inline Bounds section_bounds_absolute(int idx, double boom_center_x_in) {
    Bounds rel = section_bounds_relative(idx);
    double left_edge = boom_center_x_in - BOOM_WIDTH_IN / 2.0;
    return Bounds{left_edge + rel.lo_in, left_edge + rel.hi_in};
}

} // namespace sprayer
