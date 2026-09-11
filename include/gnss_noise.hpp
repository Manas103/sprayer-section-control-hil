#pragma once
// GnssNoiseModel: a position-noise model standing in for a real GNSS
// receiver's reported fix, in two quality profiles.
//
// RTK_FIXED: the receiver has resolved integer carrier-phase ambiguities
// against its base station; horizontal accuracy is centimeter-class.
// RTK_FLOAT: ambiguities are not yet resolved (marginal baseline, recent
// loss of lock, multipath); horizontal accuracy is materially worse,
// typically tens of centimeters, though still far better than standalone
// (non-RTK) GPS, which is meters.
//
// The two sigma_m constants below are representative figures drawn from
// commonly published RTK receiver spec sheets (e.g. u-blox ZED-F9P,
// Trimble/Emlid RTK modules quote a fixed solution around 1cm + 1ppm of
// baseline, and a float solution commonly in the 0.2-0.6m range depending
// on baseline length and multipath conditions). They are not a specific
// receiver's datasheet number and not fit to any target benchmark result;
// see the README's "Honest framing" and "Findings" sections for how the
// measured p95 excursion this model produces compares to this repo's
// resume claim.
//
// Noise is applied isotropically (independent, identically distributed on
// x and y) since a real horizontal-accuracy spec is normally quoted as a
// single circular figure, not separate along-track/cross-track numbers.

#include <random>

namespace mowing {

enum class GnssQuality { RTK_FIXED, RTK_FLOAT };

constexpr double RTK_FIXED_SIGMA_M = 0.01; // 1 cm, 1-sigma horizontal
constexpr double RTK_FLOAT_SIGMA_M = 0.30; // 30 cm, 1-sigma horizontal

inline double sigma_m_for(GnssQuality q) {
    switch (q) {
        case GnssQuality::RTK_FIXED: return RTK_FIXED_SIGMA_M;
        case GnssQuality::RTK_FLOAT: return RTK_FLOAT_SIGMA_M;
    }
    return RTK_FLOAT_SIGMA_M; // unreachable, keeps -Wall quiet on some compilers
}

struct Point2NoiseModel {
    double sigma_m;
    mutable std::mt19937 rng;
    mutable std::normal_distribution<double> dist{0.0, 1.0};

    explicit Point2NoiseModel(double sigma_m_, unsigned seed)
        : sigma_m(sigma_m_), rng(seed) {}

    // Returns a fresh, independent (dx, dy) noise draw, each ~ N(0, sigma_m).
    void sample(double &dx_m, double &dy_m) const {
        dx_m = sigma_m * dist(rng);
        dy_m = sigma_m * dist(rng);
    }
};

inline Point2NoiseModel make_noise_model(GnssQuality q, unsigned seed) {
    return Point2NoiseModel(sigma_m_for(q), seed);
}

} // namespace mowing
