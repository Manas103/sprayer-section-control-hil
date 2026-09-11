#pragma once
// Named requirements a mowing scenario can violate, and the metrics they are
// checked against. Follows the same naming convention this portfolio uses
// elsewhere (see cut-boundary-safety-supervisor's REQ-NNN ids, logged on the
// decision that fired them): each requirement has a short, stable id, is
// checked by exactly one comparison, and the id (not a free-text message) is
// what gets logged when it fires.

#include <string>
#include <vector>

namespace mowing {

// REQ-MOW-01: covered_cells/interior_cells over the whole scenario must
// meet or exceed a minimum coverage fraction (scattered, small skips
// accumulating across the field).
constexpr const char *REQ_MOW_01_MIN_COVERAGE = "REQ-MOW-01";

// REQ-MOW-02: multi_cells/covered_cells (the same overlap definition the
// sprayer profile uses) must not exceed a maximum overlap fraction.
constexpr const char *REQ_MOW_02_MAX_OVERLAP = "REQ-MOW-02";

// REQ-MOW-03: the longest contiguous run of never-mowed interior cells
// within a single raster row (i.e. a whole missed pass or a multi-pass
// skip strip, not scattered single-cell dropouts, which REQ-MOW-01 already
// covers) must not exceed a maximum length, in meters.
constexpr const char *REQ_MOW_03_MAX_SKIP_RUN = "REQ-MOW-03";

// REQ-MOW-04: the scenario's own p95 boundary excursion (see
// boundary_polygon.hpp's signed_distance_m) must not exceed a maximum, in
// meters.
constexpr const char *REQ_MOW_04_MAX_EXCURSION = "REQ-MOW-04";

struct RequirementConfig {
    double min_coverage_frac;
    double max_overlap_frac;
    double max_skip_run_m;
    double max_excursion_m;
};

struct MowMetrics {
    double coverage_frac = 0.0;
    double overlap_frac = 0.0;
    double max_skip_run_m = 0.0;
    double max_excursion_m = 0.0;
    double p95_excursion_m = 0.0;
};

// Evaluates all four requirements against measured metrics and returns the
// ids of every one that fired (empty if the scenario holds clean). Every
// requirement is always checked, independent of the others, so a scenario
// that happens to violate more than one reports all of them rather than
// stopping at the first.
inline std::vector<std::string> evaluate_requirements(const MowMetrics &m, const RequirementConfig &c) {
    std::vector<std::string> fired;
    if (m.coverage_frac < c.min_coverage_frac) fired.emplace_back(REQ_MOW_01_MIN_COVERAGE);
    if (m.overlap_frac > c.max_overlap_frac) fired.emplace_back(REQ_MOW_02_MAX_OVERLAP);
    if (m.max_skip_run_m > c.max_skip_run_m) fired.emplace_back(REQ_MOW_03_MAX_SKIP_RUN);
    if (m.p95_excursion_m > c.max_excursion_m) fired.emplace_back(REQ_MOW_04_MAX_EXCURSION);
    return fired;
}

} // namespace mowing
