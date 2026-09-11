#pragma once
// Minimal CSV reading for mowing mission-plan traces, mirroring
// csv_utils.hpp's TraceRow/read_trace_csv pattern exactly, but in meters and
// for a single mower deck rather than 24 boom sections. Kept as its own
// self-contained header (own tiny split helper, no dependency on
// csv_utils.hpp) so the mowing profile does not reach into the sprayer
// profile's files, and vice versa.

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mowing {

struct MowTraceRow {
    int pass_idx;
    int tick_idx;
    double t_s;
    double x_m;      // deck lateral center, field frame
    double y_lo_m;    // forward slice start, this pass's own 0-based frame
    double y_hi_m;    // forward slice end
    double heading_deg;
    double speed_mps;
};

inline std::vector<std::string> mow_split_csv_line(const std::string &line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) out.push_back(field);
    return out;
}

inline std::vector<MowTraceRow> read_mow_trace_csv(const std::string &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open mow trace csv: " + path);
    std::string header;
    std::getline(in, header); // discard header line
    std::vector<MowTraceRow> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        auto f = mow_split_csv_line(line);
        if (f.size() < 8) throw std::runtime_error("malformed mow trace row: " + line);
        MowTraceRow r;
        r.pass_idx = std::stoi(f[0]);
        r.tick_idx = std::stoi(f[1]);
        r.t_s = std::stod(f[2]);
        r.x_m = std::stod(f[3]);
        r.y_lo_m = std::stod(f[4]);
        r.y_hi_m = std::stod(f[5]);
        r.heading_deg = std::stod(f[6]);
        r.speed_mps = std::stod(f[7]);
        rows.push_back(r);
    }
    return rows;
}

} // namespace mowing
