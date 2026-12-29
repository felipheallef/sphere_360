#ifndef SPHERE_INTERNAL_H
#define SPHERE_INTERNAL_H

#include <cstdint>
#include <vector>

/// Upright RGB pixels, three bytes each.
struct SphereImage {
    int width;
    int height;
    std::vector<uint8_t> rgb;
};

namespace sphere {

/// A photo projected to the low-resolution panorama.
struct Projection {
    std::vector<uint32_t> pixels;
    std::vector<uint8_t> valid;
    /// 1 at the optical center, 0 at the photo edges, -1 where not visible.
    std::vector<float> score;
    /// Squared radius from the optical center, normalized to [0, 1].
    std::vector<float> rSquared;
};

/// ln(first / second) brightness measured where two frames overlap.
struct PairLogRatio {
    int first;
    int second;
    double logRatio;
};

/// Halves and restores a field, with 360° wrap, to remove cell-to-cell steps.
std::vector<float> smoothSpherical(const std::vector<float>& field, int width, int height);

std::vector<double> solveExposureGains(int count, const std::vector<PairLogRatio>& pairs);

std::vector<int32_t> coarseSeamLabels(
    const std::vector<Projection>& projections, int width, int height);

void refineSeamLabels(
    const std::vector<Projection>& projections,
    std::vector<int32_t>& labels,
    int width, int height, int iterations);

}  // namespace sphere

#endif  // SPHERE_INTERNAL_H
