// sprayer_bench: runs the closed control loop (SectionController ->
// SimulatedGpioDriver) over a recorded GPS trace, scores the result against
// an independent CoverageOracle, and prints the measured overlap/skip.
//
// Usage:
//   sprayer_bench <trace.csv> --n-passes N --boom-width-ft F
//                  --pass-length-ft L --dt-s D --oracle-cell-in C1
//                  --control-cell-in C2 --threshold T --delay-ms M
//                  [--dump-actual out.csv]

#include "boom_geometry.hpp"
#include "coverage_grid.hpp"
#include "csv_utils.hpp"
#include "gpio_driver.hpp"
#include "section_controller.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>

using namespace sprayer;

namespace {

struct Config {
    std::string trace_path;
    int n_passes = 40;
    double boom_width_ft = BOOM_WIDTH_FT;
    double pass_length_ft = 150.0;
    double dt_s = 0.02;
    double oracle_cell_in = 2.0;
    double control_cell_in = 6.0;
    double threshold = 0.5;
    double delay_ms = 0.0;
    std::string dump_actual_path;
};

double arg_double(const std::string &s) { return std::stod(s); }

Config parse_args(int argc, char **argv) {
    Config c;
    if (argc < 2) throw std::runtime_error("usage: sprayer_bench <trace.csv> [options]");
    c.trace_path = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
            return argv[++i];
        };
        if (a == "--n-passes") c.n_passes = std::stoi(next());
        else if (a == "--boom-width-ft") c.boom_width_ft = arg_double(next());
        else if (a == "--pass-length-ft") c.pass_length_ft = arg_double(next());
        else if (a == "--dt-s") c.dt_s = arg_double(next());
        else if (a == "--oracle-cell-in") c.oracle_cell_in = arg_double(next());
        else if (a == "--control-cell-in") c.control_cell_in = arg_double(next());
        else if (a == "--threshold") c.threshold = arg_double(next());
        else if (a == "--delay-ms") c.delay_ms = arg_double(next());
        else if (a == "--dump-actual") c.dump_actual_path = next();
        else throw std::runtime_error("unknown argument: " + a);
    }
    return c;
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

    std::vector<TraceRow> trace = read_trace_csv(cfg.trace_path);
    if (trace.empty()) {
        std::cerr << "error: empty trace\n";
        return 2;
    }

    double field_width_in = cfg.n_passes * cfg.boom_width_ft * 12.0;
    double field_height_in = cfg.pass_length_ft * 12.0;
    int delay_ticks = static_cast<int>(std::lround((cfg.delay_ms / 1000.0) / cfg.dt_s));

    SectionController controller(field_width_in, field_height_in, cfg.control_cell_in, cfg.threshold);
    SimulatedGpioDriver driver(N_SECTIONS, delay_ticks);
    CoverageGrid oracle(field_width_in, field_height_in, cfg.oracle_cell_in);

    std::unique_ptr<ActualStateDumper> dumper;
    if (!cfg.dump_actual_path.empty()) {
        dumper = std::make_unique<ActualStateDumper>(cfg.dump_actual_path);
    }

    int cur_pass = -1;
    long long total_ticks = 0;
    for (const TraceRow &row : trace) {
        if (row.pass_idx != cur_pass) {
            // New pass: real turns between passes take multi-second time,
            // far longer than the actuation delay modeled here, so the
            // valve bank is treated as fully settled (closed) at the start
            // of every pass. See gpio_driver.hpp's reset() comment.
            driver.reset();
            cur_pass = row.pass_idx;
        }

        std::array<bool, N_SECTIONS> commanded =
            controller.decide(row.x_in, row.y_lo_in, row.y_hi_in);
        controller.record_commanded(row.x_in, row.y_lo_in, row.y_hi_in, commanded);

        for (int s = 0; s < N_SECTIONS; ++s) driver.command(s, commanded[static_cast<size_t>(s)]);
        driver.tick();

        bool actual[N_SECTIONS];
        for (int s = 0; s < N_SECTIONS; ++s) actual[s] = driver.actual_state(s);

        for (int s = 0; s < N_SECTIONS; ++s) {
            if (!actual[s]) continue;
            Bounds b = section_bounds_absolute(s, row.x_in);
            oracle.mark(b.lo_in, b.hi_in, row.y_lo_in, row.y_hi_in);
        }

        if (dumper) dumper->write_row(row.pass_idx, row.tick_idx, row.x_in, row.y_lo_in, row.y_hi_in, actual, N_SECTIONS);

        ++total_ticks;
    }

    CoverageGrid::RectStats s = oracle.stats_full();
    double overlap_pct = s.covered_cells > 0
        ? 100.0 * static_cast<double>(s.multi_cells) / static_cast<double>(s.covered_cells)
        : 0.0;
    double skip_pct = s.total_cells > 0
        ? 100.0 * static_cast<double>(s.zero_cells) / static_cast<double>(s.total_cells)
        : 0.0;

    std::printf("trace: %s\n", cfg.trace_path.c_str());
    std::printf("n_passes: %d\n", cfg.n_passes);
    std::printf("boom_width_ft: %.4f\n", cfg.boom_width_ft);
    std::printf("pass_length_ft: %.4f\n", cfg.pass_length_ft);
    std::printf("dt_s: %.4f\n", cfg.dt_s);
    std::printf("oracle_cell_in: %.4f\n", cfg.oracle_cell_in);
    std::printf("control_cell_in: %.4f\n", cfg.control_cell_in);
    std::printf("threshold: %.4f\n", cfg.threshold);
    std::printf("delay_ms: %.4f\n", cfg.delay_ms);
    std::printf("delay_ticks: %d\n", delay_ticks);
    std::printf("total_ticks: %lld\n", total_ticks);
    std::printf("field_width_in: %.4f\n", field_width_in);
    std::printf("field_height_in: %.4f\n", field_height_in);
    std::printf("oracle_grid: %d x %d cells\n", oracle.nx(), oracle.ny());
    std::printf("total_cells: %llu\n", static_cast<unsigned long long>(s.total_cells));
    std::printf("zero_cells: %llu\n", static_cast<unsigned long long>(s.zero_cells));
    std::printf("covered_cells: %llu\n", static_cast<unsigned long long>(s.covered_cells));
    std::printf("multi_cells: %llu\n", static_cast<unsigned long long>(s.multi_cells));
    std::printf("overlap_pct: %.6f\n", overlap_pct);
    std::printf("skip_pct: %.6f\n", skip_pct);

    return 0;
}
