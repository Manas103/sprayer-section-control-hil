#pragma once
// Reads a surveyed boundary polygon from a plain text file: first line is
// the vertex count N, followed by N lines of "x_m y_m", in order (either
// winding direction; contains()/signed_distance_m() do not depend on
// winding). tools/gen_mow_trace.py writes this format; nothing in this repo
// writes it from C++, matching the CSV-trace pattern where Python generates
// and C++ only reads.

#include "boundary_polygon.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace mowing {

inline BoundaryPolygon read_polygon_txt(const std::string &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open polygon file: " + path);
    int n = 0;
    in >> n;
    if (n < 3) throw std::runtime_error("polygon file declares fewer than 3 vertices: " + path);
    std::vector<Point2> pts;
    pts.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        double x, y;
        if (!(in >> x >> y)) throw std::runtime_error("polygon file truncated: " + path);
        pts.push_back(Point2{x, y});
    }
    return BoundaryPolygon(std::move(pts));
}

} // namespace mowing
