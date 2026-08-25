#pragma once
// Minimal CSV reading/writing. No external dependency; the trace format is
// simple enough (fixed columns, no quoting/escaping needed) that a hand
// rolled reader is the right amount of tooling.

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace sprayer {

struct TraceRow {
    int pass_idx;
    int tick_idx;
    double t_s;
    double x_in;      // boom lateral center, field frame
    double y_lo_in;    // forward slice start, this pass's own 0-based frame
    double y_hi_in;    // forward slice end
    double heading_deg;
    double speed_ftps;
};

inline std::vector<std::string> split_csv_line(const std::string &line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) out.push_back(field);
    return out;
}

inline std::vector<TraceRow> read_trace_csv(const std::string &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open trace csv: " + path);
    std::string header;
    std::getline(in, header); // discard header line
    std::vector<TraceRow> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        auto f = split_csv_line(line);
        if (f.size() < 8) throw std::runtime_error("malformed trace row: " + line);
        TraceRow r;
        r.pass_idx = std::stoi(f[0]);
        r.tick_idx = std::stoi(f[1]);
        r.t_s = std::stod(f[2]);
        r.x_in = std::stod(f[3]);
        r.y_lo_in = std::stod(f[4]);
        r.y_hi_in = std::stod(f[5]);
        r.heading_deg = std::stod(f[6]);
        r.speed_ftps = std::stod(f[7]);
        rows.push_back(r);
    }
    return rows;
}

// Dumps, for each trace row, the actual (post-delay) on/off state of every
// section, for the independent Python reference oracle to cross-check
// against. One row per tick; sections as 24 trailing 0/1 columns.
class ActualStateDumper {
public:
    explicit ActualStateDumper(const std::string &path) : out_(path) {
        if (!out_) throw std::runtime_error("cannot open actual-state dump: " + path);
        out_ << "pass_idx,tick_idx,x_in,y_lo_in,y_hi_in";
        for (int i = 0; i < 24; ++i) out_ << ",s" << i;
        out_ << "\n";
    }

    void write_row(int pass_idx, int tick_idx, double x_in, double y_lo_in, double y_hi_in,
                    const bool *actual, int n) {
        out_ << pass_idx << ',' << tick_idx << ',' << x_in << ',' << y_lo_in << ',' << y_hi_in;
        for (int i = 0; i < n; ++i) out_ << ',' << (actual[i] ? 1 : 0);
        out_ << "\n";
    }

private:
    std::ofstream out_;
};

} // namespace sprayer
