#pragma once
// BoundaryPolygon: a simple (non-self-intersecting) surveyed field boundary,
// in meters, with a point-in-polygon containment test and a signed
// distance-to-nearest-edge function.
//
// Sign convention: signed_distance_m(p) is <= 0 for a point inside the
// polygon (or exactly on its edge) and > 0 for a point outside. This is the
// one number the rest of the mowing profile calls "boundary excursion": for
// a mower position p, excursion_m = max(0.0, signed_distance_m(p)), i.e. 0
// while inside, growing positive the further outside the boundary the point
// gets.
//
// This class only supports simple polygons (no self-intersecting edges);
// the constructor validates that directly rather than assuming it, since a
// self-intersecting "boundary" would make containment ambiguous.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace mowing {

struct Point2 {
    double x_m;
    double y_m;
};

struct BoundingBox {
    double min_x_m, min_y_m, max_x_m, max_y_m;
};

namespace detail {

// Standard point-to-segment distance, squared-length-free formulation.
inline double point_segment_distance(const Point2 &p, const Point2 &a, const Point2 &b) {
    double abx = b.x_m - a.x_m, aby = b.y_m - a.y_m;
    double apx = p.x_m - a.x_m, apy = p.y_m - a.y_m;
    double ab_len2 = abx * abx + aby * aby;
    double t = ab_len2 > 1e-12 ? (apx * abx + apy * aby) / ab_len2 : 0.0;
    t = std::max(0.0, std::min(1.0, t));
    double cx = a.x_m + t * abx, cy = a.y_m + t * aby;
    double dx = p.x_m - cx, dy = p.y_m - cy;
    return std::sqrt(dx * dx + dy * dy);
}

// True if segments (a1,a2) and (b1,b2) intersect, including endpoint
// touches (used only to reject genuinely crossing edges in the constructor;
// adjacent polygon edges sharing an endpoint are not tested against each
// other, see BoundaryPolygon's constructor).
inline int orientation(const Point2 &p, const Point2 &q, const Point2 &r) {
    double val = (q.y_m - p.y_m) * (r.x_m - q.x_m) - (q.x_m - p.x_m) * (r.y_m - q.y_m);
    if (std::fabs(val) < 1e-12) return 0;
    return (val > 0) ? 1 : 2;
}

inline bool on_segment(const Point2 &p, const Point2 &q, const Point2 &r) {
    return q.x_m <= std::max(p.x_m, r.x_m) + 1e-12 && q.x_m >= std::min(p.x_m, r.x_m) - 1e-12 &&
           q.y_m <= std::max(p.y_m, r.y_m) + 1e-12 && q.y_m >= std::min(p.y_m, r.y_m) - 1e-12;
}

inline bool segments_intersect(const Point2 &p1, const Point2 &q1, const Point2 &p2, const Point2 &q2) {
    int o1 = orientation(p1, q1, p2);
    int o2 = orientation(p1, q1, q2);
    int o3 = orientation(p2, q2, p1);
    int o4 = orientation(p2, q2, q1);
    if (o1 != o2 && o3 != o4) return true;
    if (o1 == 0 && on_segment(p1, p2, q1)) return true;
    if (o2 == 0 && on_segment(p1, q2, q1)) return true;
    if (o3 == 0 && on_segment(p2, p1, q2)) return true;
    if (o4 == 0 && on_segment(p2, q1, q2)) return true;
    return false;
}

} // namespace detail

class BoundaryPolygon {
public:
    explicit BoundaryPolygon(std::vector<Point2> vertices) : v_(std::move(vertices)) {
        if (v_.size() < 3) {
            throw std::invalid_argument("boundary polygon needs at least 3 vertices");
        }
        check_simple();
        compute_bbox();
    }

    // Point-in-polygon via crossing-number ray casting. A point exactly on
    // an edge is treated as inside (see signed_distance_m's boundary-
    // inclusive override, which is what actually gets used downstream; this
    // method's own boundary handling is best-effort floating point and not
    // relied on alone).
    bool contains(const Point2 &p) const {
        size_t n = v_.size();
        bool inside = false;
        for (size_t i = 0, j = n - 1; i < n; j = i++) {
            const Point2 &vi = v_[i];
            const Point2 &vj = v_[j];
            bool crosses = (vi.y_m > p.y_m) != (vj.y_m > p.y_m);
            if (crosses) {
                double x_at_y = vi.x_m + (p.y_m - vi.y_m) * (vj.x_m - vi.x_m) / (vj.y_m - vi.y_m);
                if (p.x_m < x_at_y) inside = !inside;
            }
        }
        return inside;
    }

    // Unsigned distance from p to the nearest edge segment.
    double distance_to_edge_m(const Point2 &p) const {
        double best = std::numeric_limits<double>::max();
        size_t n = v_.size();
        for (size_t i = 0, j = n - 1; i < n; j = i++) {
            double d = detail::point_segment_distance(p, v_[j], v_[i]);
            if (d < best) best = d;
        }
        return best;
    }

    // <= 0 inside (or on the boundary), > 0 outside. This is the function
    // "boundary excursion" is computed from: excursion_m = max(0.0, this).
    double signed_distance_m(const Point2 &p) const {
        double d = distance_to_edge_m(p);
        static constexpr double kOnEdgeEpsilonM = 1e-6;
        if (d <= kOnEdgeEpsilonM) return 0.0; // on the edge counts as inside
        return contains(p) ? -d : d;
    }

    const std::vector<Point2> &vertices() const { return v_; }
    const BoundingBox &bounding_box() const { return bbox_; }

private:
    void check_simple() const {
        size_t n = v_.size();
        for (size_t i = 0; i < n; ++i) {
            Point2 a1 = v_[i], a2 = v_[(i + 1) % n];
            for (size_t k = i + 1; k < n; ++k) {
                if (k == i) continue;
                // Adjacent edges share an endpoint by construction; skip
                // both the edge itself and its immediate neighbors, which
                // legitimately touch at a shared vertex.
                if (k == i + 1 || (i == 0 && k == n - 1)) continue;
                Point2 b1 = v_[k], b2 = v_[(k + 1) % n];
                if (detail::segments_intersect(a1, a2, b1, b2)) {
                    throw std::invalid_argument("boundary polygon is self-intersecting (not simple)");
                }
            }
        }
    }

    void compute_bbox() {
        bbox_.min_x_m = bbox_.max_x_m = v_[0].x_m;
        bbox_.min_y_m = bbox_.max_y_m = v_[0].y_m;
        for (const Point2 &p : v_) {
            bbox_.min_x_m = std::min(bbox_.min_x_m, p.x_m);
            bbox_.max_x_m = std::max(bbox_.max_x_m, p.x_m);
            bbox_.min_y_m = std::min(bbox_.min_y_m, p.y_m);
            bbox_.max_y_m = std::max(bbox_.max_y_m, p.y_m);
        }
    }

    std::vector<Point2> v_;
    BoundingBox bbox_{};
};

} // namespace mowing
