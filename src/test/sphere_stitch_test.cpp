#include "sphere_core.h"
#include "sphere_internal.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

/// Frame 3 is darker than its only neighbor; the correction must reach it even
/// though it never overlaps frame 0.
static void testExposureGainsPropagateAcrossChain() {
    const auto gains = sphere::solveExposureGains(
        4, {{0, 1, 0.0}, {1, 2, 0.0}, {2, 3, std::log(1.0 / 0.8)}});
    assert(gains.size() == 4);
    assert(gains[3] > gains[2] * 1.08);
    for (double gain : gains) assert(gain >= 0.75 && gain <= 1.33);
}

/// An object seen by one photo only must not be cut in half.
static void testSeamAvoidsParallaxObject() {
    const int width = 20, height = 10, count = width * height;
    sphere::Projection a{std::vector<uint32_t>(count, 0xfff0f0f0u), std::vector<uint8_t>(count, 1),
                         std::vector<float>(count), {}};
    sphere::Projection b = a;
    for (int p = 0; p < count; ++p) {
        b.score[p] = static_cast<float>(p % width) / width;
        a.score[p] = 1.0f - b.score[p];
    }
    for (int y = 2; y <= 7; ++y) {
        for (int x = 9; x <= 11; ++x) a.pixels[y * width + x] = 0xff101010u;
    }
    const std::vector<sphere::Projection> frames{a, b};
    auto labels = sphere::coarseSeamLabels(frames, width, height);
    sphere::refineSeamLabels(frames, labels, width, height, 4);
    for (int y = 3; y <= 6; ++y) {
        assert(labels[y * width + 9] == labels[y * width + 10]);
    }
}

static void testCallsOutOfOrderAreRejected() {
    SphereStitcher* stitcher = sphere_stitcher_create(1, 64, 32, 128, 64);
    assert(stitcher);
    SphereImage image{8, 8, std::vector<uint8_t>(8 * 8 * 3, 100)};
    SphereStitchStats stats;
    int32_t length = 0;
    assert(!sphere_stitcher_solve_seams(stitcher, 3));
    assert(!sphere_stitcher_compose(stitcher, 0, &image));
    assert(!sphere_stitcher_blend(stitcher));
    assert(!sphere_stitcher_finish(stitcher, &stats));
    assert(!sphere_stitcher_encode_jpeg(stitcher, 95, &length));
    sphere_stitcher_free(stitcher);
    assert(!sphere_stitcher_create(0, 64, 32, 128, 64));
    const uint8_t garbage[4] = {1, 2, 3, 4};
    assert(!sphere_image_decode_jpeg(garbage, 4, 1, 2048));
}

int main() {
    testExposureGainsPropagateAcrossChain();
    testSeamAvoidsParallaxObject();
    testCallsOutOfOrderAreRejected();
    std::puts("sphere_stitch_test: ok");
}
