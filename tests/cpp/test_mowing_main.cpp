// Hand-rolled main() check suite for the mowing coverage and
// boundary-validation profile, kept as a sibling binary to
// tests/cpp/test_main.cpp (the sprayer profile's own suite) rather than
// added to it, so the sprayer profile's 97 checks are never at risk of
// being touched by this profile's development. Covers the boundary polygon
// (containment, signed distance, concave shapes, the self-intersection
// guard), the GNSS noise model's statistical sanity, the coverage-grid
// interior-masking/skip-run scan, and requirement evaluation.

#include "boundary_polygon.hpp"
#include "coverage_grid.hpp"
#include "gnss_noise.hpp"
#include "mow_requirements.hpp"
#include "mow_scoring.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace mowing;

namespace {
int g_checks = 0;
int g_failures = 0;

void check(bool cond, const std::string &label) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL: %s\n", label.c_str());
    }
}

void check_near(double got, double want, double tol, const std::string &label) {
    check(std::fabs(got - want) <= tol, label + " (got " + std::to_string(got) +
                                             ", want " + std::to_string(want) + ")");
}
} // namespace

static void test_square_polygon() {
    // 10x10 square, corners at (0,0)-(10,0)-(10,10)-(0,10).
    BoundaryPolygon sq({Point2{0, 0}, Point2{10, 0}, Point2{10, 10}, Point2{0, 10}});

    check(sq.contains(Point2{5, 5}), "center of square is inside");
    check(!sq.contains(Point2{-1, 5}), "point left of square is outside");
    check(!sq.contains(Point2{11, 5}), "point right of square is outside");
    check(!sq.contains(Point2{5, -1}), "point below square is outside");
    check(!sq.contains(Point2{5, 11}), "point above square is outside");

    check_near(sq.signed_distance_m(Point2{5, 5}), -5.0, 1e-9, "center is 5m inside (nearest edge is 5m away)");
    check_near(sq.signed_distance_m(Point2{0, 5}), 0.0, 1e-6, "point exactly on left edge is 0 (inside, boundary)");
    check_near(sq.signed_distance_m(Point2{-3, 5}), 3.0, 1e-9, "point 3m left of square is +3m outside");
    check_near(sq.signed_distance_m(Point2{10, 10}), 0.0, 1e-6, "corner point is 0 (on the boundary)");

    // A point outside near a corner: nearest edge point is the corner
    // itself, distance is straight-line to that corner.
    check_near(sq.signed_distance_m(Point2{13, 14}), std::sqrt(3.0 * 3.0 + 4.0 * 4.0), 1e-9,
               "outside-near-corner distance is straight-line to the corner");

    const BoundingBox &bb = sq.bounding_box();
    check_near(bb.min_x_m, 0.0, 1e-9, "bbox min_x");
    check_near(bb.max_x_m, 10.0, 1e-9, "bbox max_x");
}

static void test_concave_l_shape_polygon() {
    // An L-shape: a 10x10 square with a 5x5 notch cut from its top-right
    // corner. Vertices CCW starting at origin.
    BoundaryPolygon L({
        Point2{0, 0}, Point2{10, 0}, Point2{10, 5}, Point2{5, 5}, Point2{5, 10}, Point2{0, 10}
    });
    check(L.contains(Point2{2, 2}), "L-shape: point in the main body is inside");
    check(L.contains(Point2{8, 2}), "L-shape: point in the lower-right leg is inside");
    check(!L.contains(Point2{8, 8}), "L-shape: point in the notch is outside, even though it's inside the bbox");
    check(L.contains(Point2{2, 8}), "L-shape: point in the upper-left leg is inside");
}

static void test_self_intersection_rejected() {
    bool threw = false;
    try {
        // Bowtie: (0,0)-(10,10)-(10,0)-(0,10) crosses itself in the middle.
        BoundaryPolygon bad({Point2{0, 0}, Point2{10, 10}, Point2{10, 0}, Point2{0, 10}});
    } catch (const std::invalid_argument &) {
        threw = true;
    }
    check(threw, "self-intersecting (bowtie) polygon is rejected at construction");

    bool threw_small = false;
    try {
        BoundaryPolygon too_small({Point2{0, 0}, Point2{1, 0}});
    } catch (const std::invalid_argument &) {
        threw_small = true;
    }
    check(threw_small, "a 2-vertex 'polygon' is rejected at construction");
}

static void test_gnss_noise_statistics() {
    // Draw many samples and check the empirical std against sigma; this is
    // a statistical sanity check (loose tolerance), not an exact identity.
    for (GnssQuality q : {GnssQuality::RTK_FIXED, GnssQuality::RTK_FLOAT}) {
        Point2NoiseModel model = make_noise_model(q, 777);
        const int n = 20000;
        double sum_sq = 0.0, sum = 0.0;
        for (int i = 0; i < n; ++i) {
            double dx, dy;
            model.sample(dx, dy);
            sum += dx + dy;
            sum_sq += dx * dx + dy * dy;
        }
        double mean = sum / (2.0 * n);
        double var = sum_sq / (2.0 * n) - mean * mean;
        double sigma_hat = std::sqrt(var);
        double sigma_true = sigma_m_for(q);
        check(std::fabs(mean) < sigma_true * 0.05, "gnss noise mean is close to 0");
        check(std::fabs(sigma_hat - sigma_true) < sigma_true * 0.05,
              "gnss noise empirical sigma matches sigma_m_for(quality) within 5%");
    }
    check(RTK_FLOAT_SIGMA_M > RTK_FIXED_SIGMA_M,
          "RTK_FLOAT sigma is materially larger than RTK_FIXED sigma");
}

static void test_coverage_stats_and_skip_run() {
    // 10 cells wide x 1 tall, cell = 1m. Interior is all 10 cells. Mark
    // cells 0-3 and 7-9 once each; cells 4-6 (a contiguous 3-cell run) are
    // never marked.
    sprayer::CoverageGrid grid(10.0, 1.0, 1.0);
    grid.mark(0.0, 4.0, 0.0, 1.0);
    grid.mark(7.0, 10.0, 0.0, 1.0);
    grid.mark(0.0, 1.0, 0.0, 1.0); // cell 0 marked twice -> overlap

    std::vector<bool> mask(10, true);
    CoverageStats s = compute_coverage_stats(grid, mask);
    check(s.interior_cells == 10, "10 interior cells");
    check(s.covered_interior_cells == 7, "7 covered cells (0-3, 7-9)");
    check(s.zero_interior_cells == 3, "3 never-mowed cells (4-6)");
    check(s.multi_interior_cells == 1, "1 double-mowed cell (cell 0)");
    check_near(s.max_skip_run_m, 3.0, 1e-9, "longest contiguous skip run is 3m (cells 4-6)");
    check_near(coverage_fraction(s), 0.7, 1e-9, "coverage fraction 7/10");
    check_near(overlap_fraction(s), 1.0 / 7.0, 1e-9, "overlap fraction 1/7");

    // Now mark cells 4-6 as exterior (outside the boundary polygon): the
    // skip run inside that gap should no longer count as a skip at all,
    // since REQ-MOW-03 only ever concerns interior ground.
    std::vector<bool> mask2 = {true, true, true, true, false, false, false, true, true, true};
    CoverageStats s2 = compute_coverage_stats(grid, mask2);
    check(s2.interior_cells == 7, "7 interior cells once 4-6 are marked exterior");
    check(s2.zero_interior_cells == 0, "0 skipped interior cells once the gap is exterior");
    check_near(s2.max_skip_run_m, 0.0, 1e-9, "no interior skip run once the gap is exterior");
}

static void test_requirement_evaluation() {
    RequirementConfig cfg{0.90, 0.20, 2.0, 0.15};

    MowMetrics clean{0.98, 0.05, 0.5, 0.02, 0.03};
    check(evaluate_requirements(clean, cfg).empty(), "a clean scenario fires no requirements");

    MowMetrics low_coverage{0.80, 0.05, 0.5, 0.02, 0.03};
    std::vector<std::string> f1 = evaluate_requirements(low_coverage, cfg);
    check(f1.size() == 1 && f1[0] == REQ_MOW_01_MIN_COVERAGE, "coverage-only violation names REQ-MOW-01 alone");

    MowMetrics high_overlap{0.98, 0.35, 0.5, 0.02, 0.03};
    std::vector<std::string> f2 = evaluate_requirements(high_overlap, cfg);
    check(f2.size() == 1 && f2[0] == REQ_MOW_02_MAX_OVERLAP, "overlap-only violation names REQ-MOW-02 alone");

    MowMetrics long_skip{0.98, 0.05, 5.0, 0.02, 0.03};
    std::vector<std::string> f3 = evaluate_requirements(long_skip, cfg);
    check(f3.size() == 1 && f3[0] == REQ_MOW_03_MAX_SKIP_RUN, "skip-run-only violation names REQ-MOW-03 alone");

    MowMetrics excursion{0.98, 0.05, 0.5, 0.40, 0.30};
    std::vector<std::string> f4 = evaluate_requirements(excursion, cfg);
    check(f4.size() == 1 && f4[0] == REQ_MOW_04_MAX_EXCURSION, "excursion-only violation names REQ-MOW-04 alone");

    MowMetrics everything_wrong{0.10, 0.90, 20.0, 5.0, 5.0};
    std::vector<std::string> f_all = evaluate_requirements(everything_wrong, cfg);
    check(f_all.size() == 4, "a scenario violating every requirement fires all four, none masked");
}

static void test_interior_mask_matches_polygon() {
    // A 10x10 square boundary, grid built with a 2m pad, cell = 1m.
    BoundaryPolygon sq({Point2{0, 0}, Point2{10, 0}, Point2{10, 10}, Point2{0, 10}});
    double pad = 2.0;
    sprayer::CoverageGrid grid(10.0 + 2 * pad, 10.0 + 2 * pad, 1.0);
    std::vector<bool> mask = build_interior_mask(grid, sq, -pad, -pad);

    // Cell (0,0) in grid space has its center at world (-pad+0.5, -pad+0.5)
    // = (-1.5,-1.5), outside the square.
    check(!mask[0], "grid corner cell (pure padding) is exterior");

    // The cell whose center is world (5.0, 5.0) (grid-local (5+pad, 5+pad))
    // is the square's own center, interior.
    int nx = grid.nx();
    int ix = static_cast<int>(5.0 + pad); // cell index whose center is world x=5.5, still interior
    int iy = ix;
    check(mask[static_cast<size_t>(iy) * static_cast<size_t>(nx) + static_cast<size_t>(ix)],
          "grid cell at the square's own center is interior");
}

int main() {
    test_square_polygon();
    test_concave_l_shape_polygon();
    test_self_intersection_rejected();
    test_gnss_noise_statistics();
    test_coverage_stats_and_skip_run();
    test_requirement_evaluation();
    test_interior_mask_matches_polygon();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
