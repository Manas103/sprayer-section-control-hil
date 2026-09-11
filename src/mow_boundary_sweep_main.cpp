// mow_boundary_sweep: the RTK-fixed vs RTK-float boundary-excursion
// benchmark. Dedicated to one maneuver, the safety-critical one for a real
// robotic mower's boundary validation: tracking directly along the surveyed
// boundary edge (a standard first pass in commercial autonomous mowing,
// "mow the perimeter, then fill the interior"), so the mower's true
// simulated position is, by construction, exactly on the boundary
// (signed_distance_m == 0) at every point along the walk. This isolates
// GNSS-noise-driven excursion from mission-plan margin choices: any
// measured excursion here comes only from the noise model, not from how
// much safety margin a particular mission plan happened to leave.
//
// For a given GNSS quality, runs --reps independent repetitions (each a
// full walk around the boundary with its own noise seed), pools every
// tick's excursion sample from every repetition into one set, and reports
// the 95th percentile of that pooled set. This is the one command behind
// this repo's "RTK-fixed vs RTK-float p95 boundary excursion" claim; see
// the README's Findings section for whether the measured numbers matched
// the resume's claimed 0.02m / 0.46m.
//
// Usage:
//   mow_boundary_sweep --width-m W --height-m H --tick-step-m D
//                       --gnss-quality rtk_fixed|rtk_float
//                       --reps N --base-seed S [--sigma-m OVERRIDE]
//                       [--vertex-jitter-m J] [--dump-samples out.csv]

#include "boundary_polygon.hpp"
#include "gnss_noise.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

using namespace mowing;

namespace {

struct Config {
    double width_m = 40.0;
    double height_m = 25.0;
    double tick_step_m = 0.10;
    std::string gnss_quality_str = "rtk_fixed";
    int reps = 200;
    unsigned base_seed = 1000;
    bool has_sigma_override = false;
    double sigma_override_m = 0.0;
    double vertex_jitter_m = 0.08; // "surveyed", not a perfect rectangle
    std::string dump_samples_path;
};

double arg_double(const std::string &s) { return std::stod(s); }

Config parse_args(int argc, char **argv) {
    Config c;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
            return argv[++i];
        };
        if (a == "--width-m") c.width_m = arg_double(next());
        else if (a == "--height-m") c.height_m = arg_double(next());
        else if (a == "--tick-step-m") c.tick_step_m = arg_double(next());
        else if (a == "--gnss-quality") c.gnss_quality_str = next();
        else if (a == "--reps") c.reps = std::stoi(next());
        else if (a == "--base-seed") c.base_seed = static_cast<unsigned>(std::stoul(next()));
        else if (a == "--sigma-m") { c.sigma_override_m = arg_double(next()); c.has_sigma_override = true; }
        else if (a == "--vertex-jitter-m") c.vertex_jitter_m = arg_double(next());
        else if (a == "--dump-samples") c.dump_samples_path = next();
        else throw std::runtime_error("unknown argument: " + a);
    }
    return c;
}

GnssQuality parse_quality(const std::string &s) {
    if (s == "rtk_fixed") return GnssQuality::RTK_FIXED;
    if (s == "rtk_float") return GnssQuality::RTK_FLOAT;
    throw std::runtime_error("unknown --gnss-quality: " + s);
}

// Walks the polygon's own edges in order, emitting a true (on-edge) point
// every tick_step_m of arc length (last segment of each edge may be
// shorter). Order of edges/points does not matter for the pooled-percentile
// statistic this program computes.
std::vector<Point2> walk_perimeter(const BoundaryPolygon &poly, double tick_step_m) {
    std::vector<Point2> pts;
    const std::vector<Point2> &v = poly.vertices();
    size_t n = v.size();
    for (size_t i = 0; i < n; ++i) {
        Point2 a = v[i];
        Point2 b = v[(i + 1) % n];
        double dx = b.x_m - a.x_m, dy = b.y_m - a.y_m;
        double len = std::sqrt(dx * dx + dy * dy);
        int steps = std::max(1, static_cast<int>(std::ceil(len / tick_step_m)));
        for (int s = 0; s < steps; ++s) {
            double t = static_cast<double>(s) / static_cast<double>(steps);
            pts.push_back(Point2{a.x_m + t * dx, a.y_m + t * dy});
        }
    }
    return pts;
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

    // A fixed, small perturbation of an axis-aligned rectangle's 4 corners,
    // deterministic given --vertex-jitter-m and a fixed internal seed (not
    // --base-seed, so the boundary shape itself does not change across
    // repetitions or between the two GNSS-quality configurations being
    // compared).
    std::mt19937 shape_rng(42);
    std::normal_distribution<double> jitter_dist(0.0, 1.0);
    auto jitter = [&]() { return cfg.vertex_jitter_m * jitter_dist(shape_rng); };
    std::vector<Point2> verts = {
        Point2{0.0 + jitter(), 0.0 + jitter()},
        Point2{cfg.width_m + jitter(), 0.0 + jitter()},
        Point2{cfg.width_m + jitter(), cfg.height_m + jitter()},
        Point2{0.0 + jitter(), cfg.height_m + jitter()},
    };
    BoundaryPolygon poly(verts);

    std::vector<Point2> true_pts = walk_perimeter(poly, cfg.tick_step_m);

    GnssQuality quality = parse_quality(cfg.gnss_quality_str);
    double sigma_m = cfg.has_sigma_override ? cfg.sigma_override_m : sigma_m_for(quality);

    std::vector<double> pooled;
    pooled.reserve(true_pts.size() * static_cast<size_t>(cfg.reps));

    std::ofstream dump;
    if (!cfg.dump_samples_path.empty()) {
        dump.open(cfg.dump_samples_path);
        dump << "rep,excursion_m\n";
    }

    for (int rep = 0; rep < cfg.reps; ++rep) {
        Point2NoiseModel noise(sigma_m, cfg.base_seed + static_cast<unsigned>(rep));
        for (const Point2 &tp : true_pts) {
            double dx_m, dy_m;
            noise.sample(dx_m, dy_m);
            Point2 measured{tp.x_m + dx_m, tp.y_m + dy_m};
            double excursion = std::max(0.0, poly.signed_distance_m(measured));
            pooled.push_back(excursion);
            if (dump.is_open()) dump << rep << "," << excursion << "\n";
        }
    }

    std::sort(pooled.begin(), pooled.end());
    auto pct = [&](double p) -> double {
        if (pooled.empty()) return 0.0;
        size_t rank = static_cast<size_t>(std::ceil(p * static_cast<double>(pooled.size())));
        if (rank == 0) rank = 1;
        if (rank > pooled.size()) rank = pooled.size();
        return pooled[rank - 1];
    };
    double mean = 0.0;
    for (double v : pooled) mean += v;
    mean = pooled.empty() ? 0.0 : mean / static_cast<double>(pooled.size());

    std::printf("gnss_quality: %s\n", cfg.gnss_quality_str.c_str());
    std::printf("sigma_m: %.4f\n", sigma_m);
    std::printf("width_m: %.4f\n", cfg.width_m);
    std::printf("height_m: %.4f\n", cfg.height_m);
    std::printf("tick_step_m: %.4f\n", cfg.tick_step_m);
    std::printf("reps: %d\n", cfg.reps);
    std::printf("base_seed: %u\n", cfg.base_seed);
    std::printf("points_per_rep: %zu\n", true_pts.size());
    std::printf("pooled_samples: %zu\n", pooled.size());
    std::printf("mean_excursion_m: %.6f\n", mean);
    std::printf("p50_excursion_m: %.6f\n", pct(0.50));
    std::printf("p95_excursion_m: %.6f\n", pct(0.95));
    std::printf("p99_excursion_m: %.6f\n", pct(0.99));
    std::printf("max_excursion_m: %.6f\n", pooled.empty() ? 0.0 : pooled.back());

    return 0;
}
