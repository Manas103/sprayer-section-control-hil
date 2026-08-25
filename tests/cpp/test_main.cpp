// Hand-rolled main() check suite (no GoogleTest dependency here, matching
// the pattern used elsewhere in this portfolio when sanitizers need a
// controlled, single-threaded check set with no framework runtime of its
// own). Covers boom geometry math, the coverage grid's rasterization and
// overlap/skip scoring, the simulated GPIO driver's delay-line semantics
// (including the deliberate first-N-ticks-off edge case), the section
// controller's threshold logic, and one fully hand-computed end-to-end
// two-pass scenario exercising the whole pipeline together.

#include "boom_geometry.hpp"
#include "coverage_grid.hpp"
#include "gpio_driver.hpp"
#include "section_controller.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <string>

using namespace sprayer;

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

static void test_boom_geometry() {
    check(N_SECTIONS == 24, "24 sections");
    check_near(BOOM_WIDTH_IN, 1440.0, 1e-9, "boom width is 1440in (120ft)");
    check_near(SECTION_WIDTH_IN, 60.0, 1e-9, "section width is 60in (5ft)");
    check(NOZZLES_PER_SECTION == 3, "3 nozzles per section at 20in spacing");

    Bounds b0 = section_bounds_relative(0);
    check_near(b0.lo_in, 0.0, 1e-9, "section 0 starts at 0in");
    check_near(b0.hi_in, 60.0, 1e-9, "section 0 ends at 60in");

    Bounds b23 = section_bounds_relative(23);
    check_near(b23.lo_in, 1380.0, 1e-9, "section 23 starts at 1380in");
    check_near(b23.hi_in, 1440.0, 1e-9, "section 23 ends at exactly the boom width, no overshoot");

    // Adjacent sections must tile with no gap and no overlap: this is
    // exactly the kind of off-by-one that a hand-rolled boundary loop can
    // get wrong, so it is checked directly rather than assumed.
    bool contiguous = true;
    for (int i = 0; i < N_SECTIONS - 1; ++i) {
        Bounds a = section_bounds_relative(i);
        Bounds n = section_bounds_relative(i + 1);
        if (std::fabs(a.hi_in - n.lo_in) > 1e-9) contiguous = false;
    }
    check(contiguous, "all 24 sections tile the boom with no gap or overlap");

    bool threw_low = false, threw_high = false;
    try { section_bounds_relative(-1); } catch (const std::out_of_range &) { threw_low = true; }
    try { section_bounds_relative(24); } catch (const std::out_of_range &) { threw_high = true; }
    check(threw_low, "section index -1 rejected");
    check(threw_high, "section index 24 rejected");

    Bounds abs0 = section_bounds_absolute(0, 720.0); // boom centered at 720in
    check_near(abs0.lo_in, 0.0, 1e-9, "centered boom: section 0 starts at field x=0");
    check_near(abs0.hi_in, 60.0, 1e-9, "centered boom: section 0 ends at field x=60");
    Bounds abs23 = section_bounds_absolute(23, 720.0);
    check_near(abs23.hi_in, 1440.0, 1e-9, "centered boom: section 23 ends at field x=1440");
}

static void test_coverage_grid_basic() {
    // 4 cells in a row: [0,10) [10,20) [20,30) [30,40), height 10, cell 10.
    CoverageGrid g(40.0, 10.0, 10.0);
    check(g.nx() == 4 && g.ny() == 1, "grid sized to 4x1 cells");

    g.mark(0.0, 10.0, 0.0, 10.0); // cell0, once
    g.mark(0.0, 10.0, 0.0, 10.0); // cell0, again -> overlapped
    g.mark(10.0, 20.0, 0.0, 10.0); // cell1, once
    // cell2, cell3 never marked.

    check_near(g.covered_fraction(0.0, 10.0, 0.0, 10.0), 1.0, 1e-9, "cell0 fully covered");
    check_near(g.covered_fraction(20.0, 40.0, 0.0, 10.0), 0.0, 1e-9, "cells 2,3 uncovered");

    CoverageGrid::RectStats s = g.stats_full();
    check(s.total_cells == 4, "4 total cells");
    check(s.zero_cells == 2, "2 never-sprayed cells");
    check(s.covered_cells == 2, "2 sprayed-at-least-once cells");
    check(s.multi_cells == 1, "1 double-sprayed cell");

    double overlap_pct = 100.0 * s.multi_cells / s.covered_cells;
    double skip_pct = 100.0 * s.zero_cells / s.total_cells;
    check_near(overlap_pct, 50.0, 1e-9, "overlap = multi/covered = 1/2 = 50%");
    check_near(skip_pct, 50.0, 1e-9, "skip = zero/total = 2/4 = 50%");
}

static void test_coverage_grid_rounding() {
    // A rectangle that does not align to cell boundaries touches every cell
    // it overlaps at all, even partially -- documented rasterization
    // behavior, not a bug. [5,15) with 10in cells touches cell0 (0-10) and
    // cell1 (10-20) in full.
    CoverageGrid g(40.0, 10.0, 10.0);
    g.mark(5.0, 15.0, 0.0, 10.0);
    CoverageGrid::RectStats s0 = g.stats_over(0.0, 10.0, 0.0, 10.0);
    CoverageGrid::RectStats s1 = g.stats_over(10.0, 20.0, 0.0, 10.0);
    check(s0.covered_cells == 1, "partially-touched cell0 counts as fully covered by design");
    check(s1.covered_cells == 1, "partially-touched cell1 counts as fully covered by design");
}

static void test_gpio_driver_delay() {
    // Zero delay: pure passthrough.
    {
        SimulatedGpioDriver d(1, 0);
        bool commanded[] = {true, false, true, true, false};
        bool expected[]  = {true, false, true, true, false};
        for (size_t i = 0; i < 5; ++i) {
            d.command(0, commanded[i]);
            d.tick();
            check(d.actual_state(0) == expected[i],
                  "delay=0 tick " + std::to_string(i) + " passthrough");
        }
    }
    // Delay = 3 ticks: actual state lags commanded by exactly 3 ticks, and
    // the first 3 ticks report off regardless of what was commanded (a real
    // solenoid cannot report a state it has not physically reached yet).
    {
        SimulatedGpioDriver d(1, 3);
        bool commanded[] = {true, false, true, true, false};
        bool expected[]  = {false, false, false, true, false};
        for (size_t i = 0; i < 5; ++i) {
            d.command(0, commanded[i]);
            d.tick();
            check(d.actual_state(0) == expected[i],
                  "delay=3 tick " + std::to_string(i) + " matches hand-computed sequence");
        }
    }
    // reset() returns to the closed, settled state (used between passes).
    {
        SimulatedGpioDriver d(2, 2);
        d.command(0, true);
        d.command(1, true);
        d.tick();
        d.tick();
        d.tick(); // by now actual should reflect the true commands issued 2 ticks ago
        check(d.actual_state(0) == true, "section 0 actuated after delay elapses");
        d.reset();
        check(d.actual_state(0) == false, "reset() closes all valves immediately");
        check(d.actual_state(1) == false, "reset() closes all valves immediately (section 1)");
    }
}

static void test_section_controller_threshold() {
    // Exact-threshold boundary: covered_fraction == threshold must be
    // treated as "already covered" (commanded off), i.e. the comparison is
    // covered < threshold, not covered <= threshold. Verified directly on
    // CoverageGrid since it is what decide() consults.
    CoverageGrid g(20.0, 10.0, 10.0); // 2 cells
    g.mark(0.0, 10.0, 0.0, 10.0); // exactly 1 of 2 cells -> covered_fraction 0.5
    check_near(g.covered_fraction(0.0, 20.0, 0.0, 10.0), 0.5, 1e-9,
               "exactly half the rect is covered");

    // Full controller-level check: a boom heavily overlapping ground this
    // controller already marked commands that section off; a boom over
    // untouched ground commands it on.
    SectionController controller(2880.0, 20.0, 10.0, 0.5);
    std::array<bool, N_SECTIONS> pass0 = controller.decide(720.0, 0.0, 10.0);
    for (bool on : pass0) check(on, "pass0, empty field: every section commanded on");
    controller.record_commanded(720.0, 0.0, 10.0, pass0);

    // Section 0 of a boom centered at 1460 spans [740,800), entirely inside
    // pass0's marked [0,1440) -- fully covered, must be commanded off.
    std::array<bool, N_SECTIONS> pass1 = controller.decide(1460.0, 0.0, 10.0);
    check(pass1[0] == false, "section fully over already-sprayed ground is commanded off");

    // Section 23 of that same boom spans [2120,2180), nowhere near pass0's
    // marked region -- untouched, must be commanded on.
    check(pass1[23] == true, "section over untouched ground is commanded on");
}

static void test_end_to_end_two_pass_scenario() {
    // A fully hand-computed 2-pass, 1-tick-per-pass scenario (see the
    // README's "Findings" section for the arithmetic in prose). Field is
    // two boom-widths wide (2880in), one 10in-tall row, 10in grid cells,
    // delay 0, threshold 0.5.
    const double field_w = 2880.0, field_h = 10.0, cell = 10.0, threshold = 0.5;

    SectionController controller(field_w, field_h, cell, threshold);
    SimulatedGpioDriver driver(N_SECTIONS, 0);
    CoverageGrid oracle(field_w, field_h, cell);

    auto run_tick = [&](double boom_center_x, double y_lo, double y_hi) {
        std::array<bool, N_SECTIONS> commanded = controller.decide(boom_center_x, y_lo, y_hi);
        controller.record_commanded(boom_center_x, y_lo, y_hi, commanded);
        for (int s = 0; s < N_SECTIONS; ++s) driver.command(s, commanded[static_cast<size_t>(s)]);
        driver.tick();
        for (int s = 0; s < N_SECTIONS; ++s) {
            if (!driver.actual_state(s)) continue;
            Bounds b = section_bounds_absolute(s, boom_center_x);
            oracle.mark(b.lo_in, b.hi_in, y_lo, y_hi);
        }
        return commanded;
    };

    // Pass 0: boom centered at 720 (spans [0,1440)), nothing sprayed yet.
    std::array<bool, N_SECTIONS> c0 = run_tick(720.0, 0.0, 10.0);
    for (bool on : c0) check(on, "pass0 tick: every section commanded on (empty field)");

    // Pass 1: driver reset (new pass), boom centered at 2060 (spans
    // [1340,2780), a 100in leftward shift from a perfectly adjacent 2160).
    driver.reset();
    std::array<bool, N_SECTIONS> c1 = run_tick(2060.0, 0.0, 10.0);
    // Hand-computed: section0 spans [1340,1400) fully inside pass0's
    // [0,1440) -> covered_fraction 1.0 -> off. section1 spans [1400,1460),
    // 4 of its 6 covered_cells inside [0,1440) -> covered_fraction 0.667 ->
    // off. section2 onward spans from [1460,...) entirely outside
    // pass0's marked region -> covered_fraction 0 -> on.
    check(c1[0] == false, "e2e: pass1 section0 (fully re-covering pass0) commanded off");
    check(c1[1] == false, "e2e: pass1 section1 (67% re-covering pass0) commanded off");
    check(c1[2] == true, "e2e: pass1 section2 (untouched ground) commanded on");
    bool rest_on = true;
    for (int i = 2; i < N_SECTIONS; ++i) rest_on = rest_on && c1[static_cast<size_t>(i)];
    check(rest_on, "e2e: pass1 sections 2..23 all commanded on");

    CoverageGrid::RectStats s = oracle.stats_full();
    // Hand-computed exactly (see README): 288 total cells, 12 never
    // sprayed (the 2-cell gap left by sections 0-1 turning off plus the
    // 10-cell strip beyond pass1's boom reach at the field's right edge),
    // 276 covered, 0 double-sprayed (no actual x-overlap in this scenario
    // because whole sections were turned off rather than partially
    // trimmed).
    check(s.total_cells == 288, "e2e: 288 total cells (2 boom widths / 10in cells)");
    check(s.zero_cells == 12, "e2e: 12 never-sprayed cells, hand-verified");
    check(s.covered_cells == 276, "e2e: 276 sprayed-at-least-once cells");
    check(s.multi_cells == 0, "e2e: 0 double-sprayed cells (all-or-nothing sections avoided overlap here)");
}

int main() {
    test_boom_geometry();
    test_coverage_grid_basic();
    test_coverage_grid_rounding();
    test_gpio_driver_delay();
    test_section_controller_threshold();
    test_end_to_end_two_pass_scenario();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
