// mow_bench: runs a mowing mission plan (a single mower deck) inside a
// surveyed boundary polygon, applies a GNSS position-noise model to the
// mower's true simulated position exactly as a real receiver would report a
// noisy fix, scores the noisy-fix trajectory against an independently
// rasterized coverage oracle (coverage fraction, overlap, longest skip
// strip) and against the boundary polygon's own signed-distance function
// (boundary excursion), and reports which of REQ-MOW-01..04, if any, fired.
//
// Usage:
//   mow_bench <trace.csv> <polygon.txt> --deck-width-m W --oracle-cell-m C
//             --gnss-quality rtk_fixed|rtk_float --seed S
//             --min-coverage-frac F --max-overlap-frac F
//             --max-skip-run-m F --max-excursion-m F
//             [--sigma-m OVERRIDE] [--grid-pad-m P]

#include "boundary_polygon.hpp"
#include "coverage_grid.hpp"
#include "gnss_noise.hpp"
#include "mow_requirements.hpp"
#include "mow_scoring.hpp"
#include "mow_trace.hpp"
#include "polygon_io.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>

using namespace mowing;

namespace {

struct Config {
    std::string trace_path;
    std::string polygon_path;
    double deck_width_m = 0.66; // ~26in, representative single-deck autonomous mower cutting width
    double oracle_cell_m = 0.10;
    std::string gnss_quality_str = "rtk_fixed";
    unsigned seed = 1;
    double min_coverage_frac = 0.90;
    double max_overlap_frac = 0.20;
    double max_skip_run_m = 2.0;
    double max_excursion_m = 0.15;
    double grid_pad_m = 1.0;
    bool has_sigma_override = false;
    double sigma_override_m = 0.0;
};

double arg_double(const std::string &s) { return std::stod(s); }

Config parse_args(int argc, char **argv) {
    Config c;
    if (argc < 3) throw std::runtime_error("usage: mow_bench <trace.csv> <polygon.txt> [options]");
    c.trace_path = argv[1];
    c.polygon_path = argv[2];
    for (int i = 3; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
            return argv[++i];
        };
        if (a == "--deck-width-m") c.deck_width_m = arg_double(next());
        else if (a == "--oracle-cell-m") c.oracle_cell_m = arg_double(next());
        else if (a == "--gnss-quality") c.gnss_quality_str = next();
        else if (a == "--seed") c.seed = static_cast<unsigned>(std::stoul(next()));
        else if (a == "--min-coverage-frac") c.min_coverage_frac = arg_double(next());
        else if (a == "--max-overlap-frac") c.max_overlap_frac = arg_double(next());
        else if (a == "--max-skip-run-m") c.max_skip_run_m = arg_double(next());
        else if (a == "--max-excursion-m") c.max_excursion_m = arg_double(next());
        else if (a == "--grid-pad-m") c.grid_pad_m = arg_double(next());
        else if (a == "--sigma-m") { c.sigma_override_m = arg_double(next()); c.has_sigma_override = true; }
        else throw std::runtime_error("unknown argument: " + a);
    }
    return c;
}

GnssQuality parse_quality(const std::string &s) {
    if (s == "rtk_fixed") return GnssQuality::RTK_FIXED;
    if (s == "rtk_float") return GnssQuality::RTK_FLOAT;
    throw std::runtime_error("unknown --gnss-quality: " + s);
}

} // namespace

int main(int argc, char **argv) {
    Config cfg;
    try {
        cfg = parse_args(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << "error: " << e.what() << "\n";
        return 2;
    }

    std::vector<MowTraceRow> trace = read_mow_trace_csv(cfg.trace_path);
    if (trace.empty()) {
        std::cerr << "error: empty trace\n";
        return 2;
    }
    BoundaryPolygon poly = read_polygon_txt(cfg.polygon_path);

    GnssQuality quality = parse_quality(cfg.gnss_quality_str);
    double sigma_m = cfg.has_sigma_override ? cfg.sigma_override_m : sigma_m_for(quality);
    Point2NoiseModel noise(sigma_m, cfg.seed);

    const BoundingBox &bbox = poly.bounding_box();
    double origin_x_m = bbox.min_x_m - cfg.grid_pad_m;
    double origin_y_m = bbox.min_y_m - cfg.grid_pad_m;
    double grid_width_m = (bbox.max_x_m - bbox.min_x_m) + 2.0 * cfg.grid_pad_m;
    double grid_height_m = (bbox.max_y_m - bbox.min_y_m) + 2.0 * cfg.grid_pad_m;

    sprayer::CoverageGrid oracle(grid_width_m, grid_height_m, cfg.oracle_cell_m);
    std::vector<bool> interior_mask = build_interior_mask(oracle, poly, origin_x_m, origin_y_m);

    double half_deck = cfg.deck_width_m / 2.0;
    std::vector<double> excursions;
    excursions.reserve(trace.size());

    for (const MowTraceRow &row : trace) {
        double dx_m, dy_m;
        noise.sample(dx_m, dy_m);
        double x_meas = row.x_m + dx_m;
        double y_lo_meas = row.y_lo_m + dy_m;
        double y_hi_meas = row.y_hi_m + dy_m;

        // Mark the oracle in grid-local coordinates (shifted by the grid's
        // own world-frame origin).
        oracle.mark(x_meas - half_deck - origin_x_m, x_meas + half_deck - origin_x_m,
                    y_lo_meas - origin_y_m, y_hi_meas - origin_y_m);

        // Boundary excursion: the most-outside of the deck's left edge,
        // center, and right edge, at the noisy/measured position, at the
        // midpoint of this tick's forward slice.
        double y_mid_meas = (y_lo_meas + y_hi_meas) / 2.0;
        double d_left = poly.signed_distance_m(Point2{x_meas - half_deck, y_mid_meas});
        double d_center = poly.signed_distance_m(Point2{x_meas, y_mid_meas});
        double d_right = poly.signed_distance_m(Point2{x_meas + half_deck, y_mid_meas});
        double worst = std::max({d_left, d_center, d_right});
        excursions.push_back(std::max(0.0, worst));
    }

    CoverageStats stats = compute_coverage_stats(oracle, interior_mask);
    MowMetrics metrics;
    metrics.coverage_frac = coverage_fraction(stats);
    metrics.overlap_frac = overlap_fraction(stats);
    metrics.max_skip_run_m = stats.max_skip_run_m;
    metrics.max_excursion_m = excursions.empty() ? 0.0 : *std::max_element(excursions.begin(), excursions.end());
    metrics.p95_excursion_m = percentile(excursions, 0.95);

    RequirementConfig req{cfg.min_coverage_frac, cfg.max_overlap_frac, cfg.max_skip_run_m, cfg.max_excursion_m};
    std::vector<std::string> fired = evaluate_requirements(metrics, req);

    std::printf("trace: %s\n", cfg.trace_path.c_str());
    std::printf("polygon: %s\n", cfg.polygon_path.c_str());
    std::printf("deck_width_m: %.4f\n", cfg.deck_width_m);
    std::printf("oracle_cell_m: %.4f\n", cfg.oracle_cell_m);
    std::printf("gnss_quality: %s\n", cfg.gnss_quality_str.c_str());
    std::printf("sigma_m: %.4f\n", sigma_m);
    std::printf("seed: %u\n", cfg.seed);
    std::printf("total_ticks: %zu\n", trace.size());
    std::printf("interior_cells: %llu\n", static_cast<unsigned long long>(stats.interior_cells));
    std::printf("covered_interior_cells: %llu\n", static_cast<unsigned long long>(stats.covered_interior_cells));
    std::printf("zero_interior_cells: %llu\n", static_cast<unsigned long long>(stats.zero_interior_cells));
    std::printf("multi_interior_cells: %llu\n", static_cast<unsigned long long>(stats.multi_interior_cells));
    std::printf("coverage_frac: %.6f\n", metrics.coverage_frac);
    std::printf("overlap_frac: %.6f\n", metrics.overlap_frac);
    std::printf("max_skip_run_m: %.6f\n", metrics.max_skip_run_m);
    std::printf("max_excursion_m: %.6f\n", metrics.max_excursion_m);
    std::printf("p95_excursion_m: %.6f\n", metrics.p95_excursion_m);
    std::printf("req_min_coverage_frac: %.6f\n", req.min_coverage_frac);
    std::printf("req_max_overlap_frac: %.6f\n", req.max_overlap_frac);
    std::printf("req_max_skip_run_m: %.6f\n", req.max_skip_run_m);
    std::printf("req_max_excursion_m: %.6f\n", req.max_excursion_m);
    if (fired.empty()) {
        std::printf("fired_requirements: none\n");
    } else {
        std::printf("fired_requirements: ");
        for (size_t i = 0; i < fired.size(); ++i) {
            if (i) std::printf(",");
            std::printf("%s", fired[i].c_str());
        }
        std::printf("\n");
    }

    return 0;
}
