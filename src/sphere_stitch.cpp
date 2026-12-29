#include "sphere_core.h"
#include "sphere_internal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <queue>
#include <vector>

#define STBI_WRITE_NO_STDIO
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-function"
#endif
#include "stb_image_write.h"
#if defined(__clang__)
#pragma clang diagnostic pop
#endif

using sphere::PairLogRatio;
using sphere::Projection;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinGain = 0.75;
constexpr double kMaxGain = 1.33;

inline int red(uint32_t c) { return static_cast<int>((c >> 16) & 0xff); }
inline int green(uint32_t c) { return static_cast<int>((c >> 8) & 0xff); }
inline int blue(uint32_t c) { return static_cast<int>(c & 0xff); }
inline uint32_t argb(int r, int g, int b) {
    return 0xff000000u | (static_cast<uint32_t>(r) << 16) | (static_cast<uint32_t>(g) << 8) |
        static_cast<uint32_t>(b);
}

struct SrgbTables {
    static constexpr int kSize = 4096;
    std::array<float, 256> toLinear;
    std::array<uint8_t, kSize + 1> toByte;

    SrgbTables() {
        for (int i = 0; i < 256; ++i) {
            const double v = i / 255.0;
            toLinear[i] = static_cast<float>(
                v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4));
        }
        for (int i = 0; i <= kSize; ++i) {
            const double v = static_cast<double>(i) / kSize;
            const double s =
                v <= 0.0031308 ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - 0.055;
            toByte[i] = static_cast<uint8_t>(std::clamp(static_cast<int>(s * 255.0 + 0.5), 0, 255));
        }
    }
};

const SrgbTables kSrgb;

inline float linear(int byte) { return kSrgb.toLinear[byte]; }
inline int srgbByte(float value) {
    return kSrgb.toByte[static_cast<int>(
        std::clamp(value, 0.0f, 1.0f) * SrgbTables::kSize + 0.5f)];
}

inline double luminance(uint32_t c) {
    return 0.299 * red(c) + 0.587 * green(c) + 0.114 * blue(c);
}
inline double linearLuminance(uint32_t c) {
    return 0.2126 * linear(red(c)) + 0.7152 * linear(green(c)) + 0.0722 * linear(blue(c));
}

/// RGB distance normalized to [0, 1]. The seam costs and the feathering gate
/// are tuned for this scale, unlike the one inside sphere_core.cpp.
inline float colorDistance(uint32_t a, uint32_t b) {
    const double dr = red(a) - red(b);
    const double dg = green(a) - green(b);
    const double db = blue(a) - blue(b);
    return static_cast<float>(std::sqrt(dr * dr + dg * dg + db * db) / 441.6729559);
}

struct Gain {
    float r, g, b;
};

inline uint32_t applyGain(uint32_t color, const Gain& gain, float radial) {
    const float r = gain.r * radial, g = gain.g * radial, b = gain.b * radial;
    if (std::abs(r - 1.0f) < 1e-4f && std::abs(g - 1.0f) < 1e-4f && std::abs(b - 1.0f) < 1e-4f) {
        return color;
    }
    return argb(srgbByte(linear(red(color)) * r), srgbByte(linear(green(color)) * g),
                srgbByte(linear(blue(color)) * b));
}

/// Bilinear sample; the caller guarantees that all four pixels exist.
inline uint32_t sample(const SphereImage& image, double u, double v) {
    const int x = static_cast<int>(u), y = static_cast<int>(v);
    const float dx = static_cast<float>(u - x), dy = static_cast<float>(v - y);
    const float w00 = (1 - dx) * (1 - dy), w10 = dx * (1 - dy);
    const float w01 = (1 - dx) * dy, w11 = dx * dy;
    const uint8_t* top = &image.rgb[(static_cast<size_t>(y) * image.width + x) * 3];
    const uint8_t* bottom = top + static_cast<size_t>(image.width) * 3;
    int c[3];
    for (int i = 0; i < 3; ++i) {
        const float value = top[i] * w00 + top[i + 3] * w10 + bottom[i] * w01 + bottom[i + 3] * w11;
        c[i] = std::min(255, static_cast<int>(value + 0.5f));
    }
    return argb(c[0], c[1], c[2]);
}

struct Pixel {
    double u, v;
};

/// World-to-photo projection.
class Lens {
public:
    Lens() = default;
    explicit Lens(const SphereCamera& c) : c_(c) {
        const double n = std::sqrt(c.qw * c.qw + c.qx * c.qx + c.qy * c.qy + c.qz * c.qz);
        const double w = c.qw / n, x = c.qx / n, y = c.qy / n, z = c.qz / n;
        // Transposed: the quaternion maps camera to world.
        const double m[9] = {
            1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y),
            2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x),
            2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)};
        std::copy(m, m + 9, m_);
        distorted_ = std::max({std::abs(c.k1), std::abs(c.k2), std::abs(c.k3), std::abs(c.p1),
                               std::abs(c.p2)}) > 1e-6;
    }

    inline bool project(double x, double y, double z, const SphereImage& image, Pixel& out) const {
        const double depth = -(m_[6] * x + m_[7] * y + m_[8] * z);
        if (depth <= 1e-4) return false;
        double px = (m_[0] * x + m_[1] * y + m_[2] * z) / depth;
        double py = -(m_[3] * x + m_[4] * y + m_[5] * z) / depth;
        if (distorted_) {
            sphere_distort_point(px, py, c_.k1, c_.k2, c_.k3, c_.p1, c_.p2, &px, &py);
        }
        out.u = c_.cx + c_.fx * px;
        out.v = c_.cy + c_.fy * py;
        return out.u >= 0.5 && out.v >= 0.5 && out.u < image.width - 1.5 &&
            out.v < image.height - 1.5;
    }

    /// Normalized offsets from the optical center.
    inline double nx(const Pixel& p) const { return std::abs(p.u - c_.cx) / std::max(c_.cx, 1.0); }
    inline double ny(const Pixel& p) const { return std::abs(p.v - c_.cy) / std::max(c_.cy, 1.0); }
    inline double rSquared(const Pixel& p) const {
        const double x = nx(p), y = ny(p);
        return std::clamp((x * x + y * y) * 0.5, 0.0, 1.0);
    }

private:
    SphereCamera c_{};
    double m_[9]{};
    bool distorted_ = false;
};

/// World directions of an equirectangular image; longitude decreases with x.
struct Directions {
    std::vector<double> lonCos, lonSin, latCos, latSin;

    Directions(int width, int height)
        : lonCos(width), lonSin(width), latCos(height), latSin(height) {
        for (int x = 0; x < width; ++x) {
            const double lon = kPi - 2.0 * kPi * (x + 0.5) / width;
            lonCos[x] = std::cos(lon);
            lonSin[x] = std::sin(lon);
        }
        for (int y = 0; y < height; ++y) {
            const double lat = kPi / 2 - kPi * (y + 0.5) / height;
            latCos[y] = std::cos(lat);
            latSin[y] = std::sin(lat);
        }
    }
};

/// Left, right, up and down neighbors: X wraps around, Y stops at the poles.
inline std::array<int, 4> neighbors(int x, int y, int width, int height) {
    const int row = y * width;
    return {row + (x == 0 ? width - 1 : x - 1), row + (x == width - 1 ? 0 : x + 1),
            std::max(0, y - 1) * width + x, std::min(height - 1, y + 1) * width + x};
}

std::vector<float> gradientMap(const Projection& frame, int width, int height) {
    std::vector<float> gradient(frame.pixels.size(), 0.0f);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int p = y * width + x;
            if (!frame.valid[p]) continue;
            const auto n = neighbors(x, y, width, height);
            const auto difference = [&](int a, int b) {
                return frame.valid[a] && frame.valid[b]
                    ? std::abs(luminance(frame.pixels[a]) - luminance(frame.pixels[b]))
                    : 0.0;
            };
            gradient[p] = static_cast<float>(
                std::min(1.0, (difference(n[0], n[1]) + difference(n[2], n[3])) / 510.0));
        }
    }
    return gradient;
}

std::vector<std::vector<float>> gradientMaps(
    const std::vector<Projection>& projections, int width, int height) {
    std::vector<std::vector<float>> maps;
    maps.reserve(projections.size());
    for (const auto& frame : projections) maps.push_back(gradientMap(frame, width, height));
    return maps;
}

/// Frame that sees a pixel closest to its optical center, or -1.
int bestFrame(const std::vector<Projection>& projections, int pixel) {
    int best = -1;
    float bestScore = -1.0f;
    for (size_t i = 0; i < projections.size(); ++i) {
        if (projections[i].valid[pixel] && projections[i].score[pixel] > bestScore) {
            best = static_cast<int>(i);
            bestScore = projections[i].score[pixel];
        }
    }
    return best;
}

Projection downsample(const Projection& source, int width, int height, int targetW, int targetH) {
    const size_t count = static_cast<size_t>(targetW) * targetH;
    Projection out{std::vector<uint32_t>(count, 0), std::vector<uint8_t>(count, 0),
                   std::vector<float>(count, -1.0f), {}};
    for (int y = 0; y < targetH; ++y) {
        const int sy = std::min(height - 1, (y * height + height / 2) / targetH);
        for (int x = 0; x < targetW; ++x) {
            const int sp = sy * width + std::min(width - 1, (x * width + width / 2) / targetW);
            const int tp = y * targetW + x;
            if (!source.valid[sp]) continue;
            out.pixels[tp] = source.pixels[sp];
            out.valid[tp] = 1;
            out.score[tp] = source.score[sp];
        }
    }
    return out;
}

/// Graph-cut on a coarse grid, then local refinement at the low resolution.
std::vector<int32_t> seamLabels(
    const std::vector<Projection>& projections, int width, int height) {
    const int coarseW = std::max(16, width / 4);
    const int coarseH = std::max(8, height / 4);
    std::vector<Projection> coarse;
    coarse.reserve(projections.size());
    for (const auto& frame : projections) {
        coarse.push_back(downsample(frame, width, height, coarseW, coarseH));
    }
    auto coarseLabels = sphere::coarseSeamLabels(coarse, coarseW, coarseH);
    if (coarse.size() > 1) {
        const size_t count = static_cast<size_t>(coarseW) * coarseH;
        std::vector<uint32_t> pixels;
        std::vector<uint8_t> valid;
        std::vector<float> score, gradients;
        pixels.reserve(count * coarse.size());
        valid.reserve(count * coarse.size());
        score.reserve(count * coarse.size());
        gradients.reserve(count * coarse.size());
        for (const auto& frame : coarse) {
            const auto gradient = gradientMap(frame, coarseW, coarseH);
            pixels.insert(pixels.end(), frame.pixels.begin(), frame.pixels.end());
            valid.insert(valid.end(), frame.valid.begin(), frame.valid.end());
            score.insert(score.end(), frame.score.begin(), frame.score.end());
            gradients.insert(gradients.end(), gradient.begin(), gradient.end());
        }
        sphere_graph_cut_seams(static_cast<int32_t>(coarse.size()), coarseW, coarseH,
                               pixels.data(), valid.data(), score.data(), gradients.data(),
                               coarseLabels.data(), 2);
    }

    std::vector<int32_t> labels(static_cast<size_t>(width) * height, -1);
    for (int y = 0; y < height; ++y) {
        const int coarseRow = std::min(coarseH - 1, y * coarseH / height) * coarseW;
        for (int x = 0; x < width; ++x) {
            const int p = y * width + x;
            const int candidate = coarseLabels[coarseRow + std::min(coarseW - 1, x * coarseW / width)];
            labels[p] = candidate >= 0 && projections[candidate].valid[p]
                ? candidate
                : bestFrame(projections, p);
        }
    }
    sphere::refineSeamLabels(projections, labels, width, height, 4);
    return labels;
}

double median(std::vector<double>& values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

std::vector<Gain> exposureGains(const std::vector<Projection>& projections) {
    const int count = static_cast<int>(projections.size());
    std::array<std::vector<PairLogRatio>, 4> pairs;  // luminance, R, G, B
    std::array<std::vector<double>, 4> values;
    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            const auto& first = projections[i];
            const auto& second = projections[j];
            for (auto& v : values) v.clear();
            for (size_t p = 0; p < first.pixels.size(); p += 7) {
                if (!first.valid[p] || !second.valid[p]) continue;
                const uint32_t a = first.pixels[p], b = second.pixels[p];
                const double la = luminance(a), lb = luminance(b);
                if (la < 25.0 || la > 225.0 || lb < 25.0 || lb > 225.0) continue;
                const auto ratio = [](double x, double y, double floor) {
                    return std::log(std::max(x, floor) / std::max(y, floor));
                };
                values[0].push_back(ratio(linearLuminance(a), linearLuminance(b), 1e-5));
                values[1].push_back(ratio(linear(red(a)), linear(red(b)), 1e-4));
                values[2].push_back(ratio(linear(green(a)), linear(green(b)), 1e-4));
                values[3].push_back(ratio(linear(blue(a)), linear(blue(b)), 1e-4));
            }
            if (values[0].size() < 32) continue;
            for (int c = 0; c < 4; ++c) pairs[c].push_back({i, j, median(values[c])});
        }
    }
    const auto base = sphere::solveExposureGains(count, pairs[0]);
    const auto r = sphere::solveExposureGains(count, pairs[1]);
    const auto g = sphere::solveExposureGains(count, pairs[2]);
    const auto b = sphere::solveExposureGains(count, pairs[3]);
    std::vector<Gain> gains;
    gains.reserve(count);
    for (int i = 0; i < count; ++i) {
        // Channels stay within 14% of the luminance gain, enough for white
        // balance differences without shifting hues.
        const double lo = std::max(base[i] * 0.86, kMinGain);
        const double hi = std::min(base[i] * 1.14, kMaxGain);
        gains.push_back({static_cast<float>(std::clamp(r[i], lo, hi)),
                         static_cast<float>(std::clamp(g[i], lo, hi)),
                         static_cast<float>(std::clamp(b[i], lo, hi))});
    }
    return gains;
}

struct Vignette {
    double c1 = 0.0;
    double c2 = 0.0;

    bool neutral() const { return std::abs(c1) < 1e-3 && std::abs(c2) < 1e-3; }
    float inverseGain(double r2) const {
        return static_cast<float>(1.0 / std::clamp(1.0 + c1 * r2 + c2 * r2 * r2, 0.68, 1.12));
    }
};

Vignette estimateVignette(
    const std::vector<Projection>& projections, const std::vector<Gain>& gains) {
    std::vector<double> logRatios, r2First, r2Second;
    for (size_t i = 0; i < projections.size(); ++i) {
        for (size_t j = i + 1; j < projections.size(); ++j) {
            const auto& first = projections[i];
            const auto& second = projections[j];
            for (size_t p = 0; p < first.pixels.size(); p += 13) {
                if (!first.valid[p] || !second.valid[p]) continue;
                const double ra = first.rSquared[p], rb = second.rSquared[p];
                if (std::abs(ra - rb) < 0.08) continue;
                const double la = luminance(first.pixels[p]), lb = luminance(second.pixels[p]);
                if (la < 30.0 || la > 220.0 || lb < 30.0 || lb > 220.0) continue;
                logRatios.push_back(
                    std::log(std::max(linearLuminance(first.pixels[p]) * gains[i].g, 1e-4) /
                             std::max(linearLuminance(second.pixels[p]) * gains[j].g, 1e-4)));
                r2First.push_back(ra);
                r2Second.push_back(rb);
            }
        }
    }
    Vignette vignette;
    if (logRatios.size() < 64 ||
        !sphere_estimate_vignette(static_cast<int32_t>(logRatios.size()), logRatios.data(),
                                  r2First.data(), r2Second.data(), &vignette.c1, &vignette.c2)) {
        return {};
    }
    return vignette;
}

/// Neighbor across the closest seam, with a weight of 0.5 on the seam that
/// fades to 0 at `radius`.
struct SeamBand {
    std::vector<int32_t> neighbor;
    std::vector<float> weight;
};

SeamBand seamBand(const std::vector<int32_t>& labels, int width, int height, int radius) {
    const size_t count = labels.size();
    SeamBand band{std::vector<int32_t>(count, -1), std::vector<float>(count, 0.0f)};
    std::vector<int> distance(count, radius + 1);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int p = y * width + x;
            if (labels[p] < 0) continue;
            for (int n : neighbors(x, y, width, height)) {
                if (labels[n] < 0 || labels[n] == labels[p]) continue;
                band.neighbor[p] = labels[n];
                distance[p] = 0;
                break;
            }
        }
    }
    for (int pass = 0; pass < radius; ++pass) {
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const int p = y * width + x;
                if (labels[p] < 0 || distance[p] == 0) continue;
                for (int n : neighbors(x, y, width, height)) {
                    if (labels[n] == labels[p] && band.neighbor[n] >= 0 &&
                        distance[n] + 1 < distance[p]) {
                        distance[p] = distance[n] + 1;
                        band.neighbor[p] = band.neighbor[n];
                    }
                }
            }
        }
    }
    for (size_t p = 0; p < count; ++p) {
        if (distance[p] > radius || band.neighbor[p] < 0) continue;
        const float t = static_cast<float>(distance[p]) / static_cast<float>(radius + 1);
        band.weight[p] = 0.5f * (1.0f - t * t * (3.0f - 2.0f * t));
    }
    return band;
}

}  // namespace

namespace sphere {

std::vector<double> solveExposureGains(int count, const std::vector<PairLogRatio>& pairs) {
    if (count <= 1 || pairs.empty()) return std::vector<double>(std::max(count, 0), 1.0);
    std::vector<double> logGains(count, 0.0);
    for (int iteration = 0; iteration < 24; ++iteration) {
        std::vector<double> sum(count, 0.0), weight(count, 0.05);
        for (const auto& pair : pairs) {
            sum[pair.second] += logGains[pair.first] + pair.logRatio;
            weight[pair.second] += 1.0;
            sum[pair.first] += logGains[pair.second] - pair.logRatio;
            weight[pair.first] += 1.0;
        }
        for (int i = 0; i < count; ++i) logGains[i] = sum[i] / weight[i];
    }
    auto sorted = logGains;
    const double middle = median(sorted);
    for (double& gain : logGains) gain = std::clamp(std::exp(gain - middle), kMinGain, kMaxGain);
    return logGains;
}

/// Each frame grows from its optical center (multi-source Dijkstra). Crossing
/// edges and parallax is cheap, so the first frame to reach an object takes all
/// of it and seams settle on smooth, consistent areas.
std::vector<int32_t> coarseSeamLabels(
    const std::vector<Projection>& projections, int width, int height) {
    const int count = width * height;
    std::vector<int32_t> labels(count, -1);
    if (projections.empty()) return labels;
    const auto gradients = gradientMaps(projections, width, height);

    std::vector<float> disagreement(count, 0.0f);
    for (int p = 0; p < count; ++p) {
        const uint32_t* first = nullptr;
        for (const auto& frame : projections) {
            if (!frame.valid[p]) continue;
            if (!first) {
                first = &frame.pixels[p];
            } else {
                disagreement[p] = std::max(disagreement[p], colorDistance(*first, frame.pixels[p]));
            }
        }
    }

    struct Node {
        float cost;
        int pixel;
        int label;
        bool operator>(const Node& other) const { return cost > other.cost; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> queue;
    std::vector<float> distance(count, std::numeric_limits<float>::infinity());
    for (size_t i = 0; i < projections.size(); ++i) {
        const auto& frame = projections[i];
        int seed = -1;
        float bestScore = -1.0f;
        for (int p = 0; p < count; ++p) {
            if (frame.valid[p] && frame.score[p] > bestScore) {
                bestScore = frame.score[p];
                seed = p;
            }
        }
        if (seed < 0) continue;
        distance[seed] = 0.0f;
        labels[seed] = static_cast<int32_t>(i);
        queue.push({0.0f, seed, static_cast<int>(i)});
    }
    while (!queue.empty()) {
        const Node current = queue.top();
        queue.pop();
        if (current.cost > distance[current.pixel]) continue;
        const auto& frame = projections[current.label];
        const auto& gradient = gradients[current.label];
        for (int n : neighbors(current.pixel % width, current.pixel / width, width, height)) {
            if (n == current.pixel || !frame.valid[n]) continue;
            const float activity = 20.0f * disagreement[n] + 6.0f * gradient[n];
            const float cost =
                current.cost + (1.0f + 0.35f * (1.0f - frame.score[n])) / (1.0f + activity);
            if (cost < distance[n]) {
                distance[n] = cost;
                labels[n] = current.label;
                queue.push({cost, n, current.label});
            }
        }
    }
    for (int p = 0; p < count; ++p) {
        if (labels[p] < 0) labels[p] = bestFrame(projections, p);
    }
    return labels;
}

void refineSeamLabels(
    const std::vector<Projection>& projections, std::vector<int32_t>& labels,
    int width, int height, int iterations) {
    const auto gradients = gradientMaps(projections, width, height);
    const int count = width * height;
    for (int iteration = 0; iteration < iterations; ++iteration) {
        const bool reverse = iteration % 2 == 1;
        for (int step = 0; step < count; ++step) {
            const int p = reverse ? count - 1 - step : step;
            const int current = labels[p];
            if (current < 0) continue;
            const auto around = neighbors(p % width, p / width, width, height);
            std::array<int, 5> candidates{};
            int candidateCount = 0;
            const auto addCandidate = [&](int id) {
                if (id < 0 || !projections[id].valid[p]) return;
                const auto end = candidates.begin() + candidateCount;
                if (std::find(candidates.begin(), end, id) == end) candidates[candidateCount++] = id;
            };
            addCandidate(current);
            for (int n : around) addCandidate(labels[n]);
            if (candidateCount <= 1) continue;

            int best = current;
            float bestCost = std::numeric_limits<float>::infinity();
            for (int c = 0; c < candidateCount; ++c) {
                const int i = candidates[c];
                const auto& frame = projections[i];
                const float gradI = gradients[i][p];
                float cost = (1.0f - frame.score[p]) * 0.22f;
                for (int q : around) {
                    const int n = labels[q];
                    if (n < 0 || n == i) continue;
                    // Color and gradient cost of cutting between p and q.
                    const auto& other = projections[n];
                    const float diffP =
                        other.valid[p] ? colorDistance(frame.pixels[p], other.pixels[p]) : 0.0f;
                    const float diffQ = frame.valid[q] && other.valid[q]
                        ? colorDistance(frame.pixels[q], other.pixels[q])
                        : diffP;
                    const float gradP = gradI + (other.valid[p] ? gradients[n][p] : 0.0f);
                    const float gradQ = (frame.valid[q] ? gradients[i][q] : gradI) +
                        (other.valid[q] ? gradients[n][q] : 0.0f);
                    cost += 0.18f + (diffP + diffQ) * 0.70f + (gradP + gradQ) * 0.325f;
                }
                if (cost < bestCost) {
                    bestCost = cost;
                    best = i;
                }
            }
            labels[p] = best;
        }
    }
}

}  // namespace sphere

struct SphereStitcher {
    SphereStitcher(int frames, int lowW, int lowH, int w, int h)
        : lowWidth(lowW), lowHeight(lowH), width(w), height(h),
          lenses(frames), projections(frames), directions(w, h), lowColumn(w), lowRow(h) {
        for (int x = 0; x < w; ++x) lowColumn[x] = std::min(lowW - 1, x * lowW / w);
        for (int y = 0; y < h; ++y) lowRow[y] = std::min(lowH - 1, y * lowH / h) * lowW;
    }

    bool hasFrame(int frame) const {
        return frame >= 0 && frame < static_cast<int>(lenses.size());
    }
    int lowIndex(int x, int y) const { return lowRow[y] + lowColumn[x]; }

    int lowWidth, lowHeight, width, height;
    std::vector<Lens> lenses;
    std::vector<Projection> projections;
    Directions directions;
    std::vector<int> lowColumn, lowRow;

    // Seam plan, at low resolution.
    std::vector<int32_t> labels;
    std::vector<Gain> gains;
    Vignette vignette;
    SeamBand band;
    std::vector<float> flowX, flowY;
    int flowPixels = 0;
    std::array<std::vector<float>, 3> lowFrequencies;

    // Panorama, at full resolution.
    std::vector<uint32_t> pixels, secondary;
    std::vector<uint8_t> covered, secondaryValid;
};

namespace {

void estimateSeamFlow(SphereStitcher& s) {
    const int count = s.lowWidth * s.lowHeight;
    std::vector<uint8_t> primary(count, 0), secondary(count, 0), inBand(count, 0);
    int bandPixels = 0;
    const auto brightness = [&](int frame, int p) {
        return static_cast<uint8_t>(
            std::clamp(luminance(s.projections[frame].pixels[p]) * s.gains[frame].g, 0.0, 255.0));
    };
    for (int p = 0; p < count; ++p) {
        const int owner = s.labels[p];
        if (owner < 0 || !s.projections[owner].valid[p]) continue;
        primary[p] = secondary[p] = brightness(owner, p);
        const int neighbor = s.band.neighbor[p];
        if (s.band.weight[p] > 0.0f && neighbor >= 0 && s.projections[neighbor].valid[p]) {
            secondary[p] = brightness(neighbor, p);
            inBand[p] = 1;
            ++bandPixels;
        }
    }
    if (bandPixels < 32) return;
    s.flowX.assign(count, 0.0f);
    s.flowY.assign(count, 0.0f);
    float mean = 0.0f;
    s.flowPixels = std::max(0, sphere_estimate_seam_flow(
        primary.data(), secondary.data(), inBand.data(), s.lowWidth, s.lowHeight, 5.0f,
        s.flowX.data(), s.flowY.data(), &mean));
}

void blendLowFrequencies(SphereStitcher& s) {
    const size_t count = static_cast<size_t>(s.lowWidth) * s.lowHeight;
    std::unique_ptr<SphereMultiBandHandle, void (*)(SphereMultiBandHandle*)> blender(
        sphere_mb_create(s.lowWidth, s.lowHeight, 5), sphere_mb_destroy);
    if (!blender) throw std::bad_alloc();
    std::vector<float> r(count), g(count), b(count), weight(count);
    for (size_t i = 0; i < s.projections.size(); ++i) {
        const auto& frame = s.projections[i];
        const Gain& gain = s.gains[i];
        for (size_t p = 0; p < count; ++p) {
            if (!frame.valid[p]) {
                r[p] = g[p] = b[p] = weight[p] = 0.0f;
                continue;
            }
            const uint32_t c = frame.pixels[p];
            const float radial = s.vignette.neutral() ? 1.0f : s.vignette.inverseGain(frame.rSquared[p]);
            r[p] = std::min(1.0f, linear(red(c)) * gain.r * radial);
            g[p] = std::min(1.0f, linear(green(c)) * gain.g * radial);
            b[p] = std::min(1.0f, linear(blue(c)) * gain.b * radial);
            weight[p] = s.labels[p] == static_cast<int>(i) ? 1.0f : 0.0f;
        }
        sphere_mb_feed(blender.get(), r.data(), g.data(), b.data(), frame.valid.data(), weight.data());
    }
    for (auto& channel : s.lowFrequencies) channel.assign(count, 0.0f);
    sphere_mb_blend(blender.get(), s.lowFrequencies[0].data(), s.lowFrequencies[1].data(),
                    s.lowFrequencies[2].data());
}

/// Secondary photo displaced by the seam flow, or its own pixel if the target
/// is not covered.
uint32_t warpedSecondary(const SphereStitcher& s, int x, int y, float dx, float dy) {
    const uint32_t fallback = s.secondary[static_cast<size_t>(y) * s.width + x];
    if (std::abs(dx) < 0.1f && std::abs(dy) < 0.1f) return fallback;
    float sx = std::fmod(static_cast<float>(x) + dx, static_cast<float>(s.width));
    if (sx < 0.0f) sx += static_cast<float>(s.width);
    const float sy = std::clamp(static_cast<float>(y) + dy, 0.0f, static_cast<float>(s.height - 1));
    const int x0 = static_cast<int>(sx) % s.width;
    const int x1 = (x0 + 1) % s.width;
    const int y0 = static_cast<int>(sy);
    const int y1 = std::min(s.height - 1, y0 + 1);
    const float fx = sx - std::floor(sx), fy = sy - static_cast<float>(y0);
    const size_t row0 = static_cast<size_t>(y0) * s.width, row1 = static_cast<size_t>(y1) * s.width;
    const size_t at[4] = {row0 + x0, row0 + x1, row1 + x0, row1 + x1};
    const float w[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
    float r = 0.5f, g = 0.5f, b = 0.5f;
    for (int i = 0; i < 4; ++i) {
        if (!s.secondaryValid[at[i]]) return fallback;
        const uint32_t c = s.secondary[at[i]];
        r += red(c) * w[i];
        g += green(c) * w[i];
        b += blue(c) * w[i];
    }
    return argb(std::min(255, static_cast<int>(r)), std::min(255, static_cast<int>(g)),
                std::min(255, static_cast<int>(b)));
}

/// Keeps the detail of the full-resolution panorama but replaces its low
/// frequencies with the multi-band result, as a regularized gain.
void correctLowFrequencies(SphereStitcher& s) {
    const size_t lowCount = static_cast<size_t>(s.lowWidth) * s.lowHeight;
    std::array<std::vector<float>, 3> ratio;
    for (auto& channel : ratio) channel.assign(lowCount, 0.0f);
    std::vector<int> samples(lowCount, 0);
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            const size_t p = static_cast<size_t>(y) * s.width + x;
            if (!s.covered[p]) continue;
            const int lp = s.lowIndex(x, y);
            ratio[0][lp] += linear(red(s.pixels[p]));
            ratio[1][lp] += linear(green(s.pixels[p]));
            ratio[2][lp] += linear(blue(s.pixels[p]));
            ++samples[lp];
        }
    }
    constexpr float kEpsilon = 0.02f;
    for (int c = 0; c < 3; ++c) {
        for (size_t lp = 0; lp < lowCount; ++lp) {
            ratio[c][lp] = samples[lp] == 0
                ? 1.0f
                : std::clamp((s.lowFrequencies[c][lp] + kEpsilon) /
                                 (ratio[c][lp] / static_cast<float>(samples[lp]) + kEpsilon),
                             static_cast<float>(kMinGain), static_cast<float>(kMaxGain));
        }
        ratio[c] = sphere::smoothSpherical(ratio[c], s.lowWidth, s.lowHeight);
    }
    const float scaleX = static_cast<float>(s.lowWidth) / static_cast<float>(s.width);
    const float scaleY = static_cast<float>(s.lowHeight) / static_cast<float>(s.height);
    for (int y = 0; y < s.height; ++y) {
        const float fy = std::clamp((static_cast<float>(y) + 0.5f) * scaleY - 0.5f, 0.0f,
                                    static_cast<float>(s.lowHeight - 1));
        const int y0 = static_cast<int>(fy);
        const int row0 = y0 * s.lowWidth;
        const int row1 = std::min(s.lowHeight - 1, y0 + 1) * s.lowWidth;
        const float wy = fy - static_cast<float>(y0);
        for (int x = 0; x < s.width; ++x) {
            const size_t p = static_cast<size_t>(y) * s.width + x;
            if (!s.covered[p]) continue;
            float fx = (static_cast<float>(x) + 0.5f) * scaleX - 0.5f;
            if (fx < 0.0f) fx += static_cast<float>(s.lowWidth);
            const int x0 = static_cast<int>(fx) % s.lowWidth;
            const int x1 = (x0 + 1) % s.lowWidth;
            const float wx = fx - std::floor(fx);
            const auto gain = [&](const std::vector<float>& field) {
                const float top = field[row0 + x0] + (field[row0 + x1] - field[row0 + x0]) * wx;
                const float bottom = field[row1 + x0] + (field[row1 + x1] - field[row1 + x0]) * wx;
                return top + (bottom - top) * wy;
            };
            const uint32_t c = s.pixels[p];
            s.pixels[p] = argb(srgbByte(linear(red(c)) * gain(ratio[0])),
                               srgbByte(linear(green(c)) * gain(ratio[1])),
                               srgbByte(linear(blue(c)) * gain(ratio[2])));
        }
    }
}

template <typename T>
void release(std::vector<T>& values) {
    std::vector<T>().swap(values);
}

}  // namespace

extern "C" {

SphereStitcher* sphere_stitcher_create(
    int32_t num_frames, int32_t low_width, int32_t low_height, int32_t width, int32_t height) {
    if (num_frames <= 0 || low_width < 16 || low_height < 8 || width < low_width ||
        height < low_height) {
        return nullptr;
    }
    try {
        return new SphereStitcher(num_frames, low_width, low_height, width, height);
    } catch (const std::bad_alloc&) {
        return nullptr;
    }
}

void sphere_stitcher_free(SphereStitcher* stitcher) { delete stitcher; }

int32_t sphere_stitcher_project(
    SphereStitcher* stitcher, int32_t frame, const SphereCamera* camera, const SphereImage* image) {
    if (!stitcher || !camera || !image || !stitcher->hasFrame(frame) || !stitcher->labels.empty()) {
        return 0;
    }
    SphereStitcher& s = *stitcher;
    try {
        const size_t count = static_cast<size_t>(s.lowWidth) * s.lowHeight;
        Projection out{std::vector<uint32_t>(count, 0), std::vector<uint8_t>(count, 0),
                       std::vector<float>(count, -1.0f), std::vector<float>(count, 0.0f)};
        const Lens lens(*camera);
        const Directions d(s.lowWidth, s.lowHeight);
        for (int y = 0; y < s.lowHeight; ++y) {
            for (int x = 0; x < s.lowWidth; ++x) {
                Pixel at;
                if (!lens.project(d.latCos[y] * d.lonCos[x], d.latCos[y] * d.lonSin[x],
                                  d.latSin[y], *image, at)) {
                    continue;
                }
                const size_t p = static_cast<size_t>(y) * s.lowWidth + x;
                out.pixels[p] = sample(*image, at.u, at.v);
                out.valid[p] = 1;
                out.score[p] = static_cast<float>(
                    std::sqrt(std::max(1.0 - lens.nx(at), 0.0) * std::max(1.0 - lens.ny(at), 0.0)));
                out.rSquared[p] = static_cast<float>(lens.rSquared(at));
            }
        }
        s.lenses[frame] = lens;
        s.projections[frame] = std::move(out);
        return 1;
    } catch (const std::bad_alloc&) {
        return 0;
    }
}

int32_t sphere_stitcher_solve_seams(SphereStitcher* stitcher, int32_t seam_radius) {
    if (!stitcher || seam_radius < 1 || !stitcher->labels.empty()) return 0;
    SphereStitcher& s = *stitcher;
    for (const auto& projection : s.projections) {
        if (projection.pixels.empty()) return 0;
    }
    try {
        auto labels = seamLabels(s.projections, s.lowWidth, s.lowHeight);
        s.gains = exposureGains(s.projections);
        s.vignette = estimateVignette(s.projections, s.gains);
        s.band = seamBand(labels, s.lowWidth, s.lowHeight, seam_radius);
        s.labels = std::move(labels);
        estimateSeamFlow(s);
        blendLowFrequencies(s);
        // Freed before the full-resolution buffers are allocated.
        release(s.projections);
        const size_t count = static_cast<size_t>(s.width) * s.height;
        s.pixels.assign(count, 0);
        s.covered.assign(count, 0);
        s.secondary.assign(count, 0);
        s.secondaryValid.assign(count, 0);
        return 1;
    } catch (const std::bad_alloc&) {
        return 0;
    }
}

double sphere_stitcher_exposure_gain(const SphereStitcher* stitcher, int32_t frame) {
    if (!stitcher || frame < 0 || frame >= static_cast<int>(stitcher->gains.size())) return 1.0;
    return stitcher->gains[frame].g;
}

int32_t sphere_stitcher_compose(SphereStitcher* stitcher, int32_t frame, const SphereImage* image) {
    if (!stitcher || !image || !stitcher->hasFrame(frame) || stitcher->secondary.empty()) return 0;
    SphereStitcher& s = *stitcher;
    const Lens& lens = s.lenses[frame];
    const bool neutral = s.vignette.neutral();
    const auto& d = s.directions;
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            const int lp = s.lowIndex(x, y);
            const bool isPrimary = s.labels[lp] == frame;
            if (!isPrimary && s.band.neighbor[lp] != frame) continue;
            Pixel at;
            if (!lens.project(d.latCos[y] * d.lonCos[x], d.latCos[y] * d.lonSin[x], d.latSin[y],
                              *image, at)) {
                continue;
            }
            const float radial = neutral ? 1.0f : s.vignette.inverseGain(lens.rSquared(at));
            const uint32_t color = applyGain(sample(*image, at.u, at.v), s.gains[frame], radial);
            const size_t p = static_cast<size_t>(y) * s.width + x;
            if (isPrimary) {
                s.pixels[p] = color;
                s.covered[p] = 1;
            } else {
                s.secondary[p] = color;
                s.secondaryValid[p] = 1;
            }
        }
    }
    return 1;
}

int32_t sphere_stitcher_blend(SphereStitcher* stitcher) {
    if (!stitcher || stitcher->secondary.empty()) return 0;
    SphereStitcher& s = *stitcher;
    const float scaleX = static_cast<float>(s.width) / static_cast<float>(s.lowWidth);
    const float scaleY = static_cast<float>(s.height) / static_cast<float>(s.lowHeight);
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            const size_t p = static_cast<size_t>(y) * s.width + x;
            if (!s.covered[p] || !s.secondaryValid[p]) continue;
            const int lp = s.lowIndex(x, y);
            if (s.band.weight[lp] <= 0.0f) continue;
            const uint32_t a = s.pixels[p];
            const uint32_t b = s.flowPixels > 0
                ? warpedSecondary(s, x, y, s.flowX[lp] * scaleX, s.flowY[lp] * scaleY)
                : s.secondary[p];
            // Photos that disagree here show parallax: blending would ghost.
            const float gate = std::clamp((0.22f - colorDistance(a, b)) / 0.14f, 0.0f, 1.0f);
            const float weight = s.band.weight[lp] * gate;
            if (weight <= 0.0f) continue;
            const auto mix = [weight](int first, int second) {
                return srgbByte(linear(first) * (1.0f - weight) + linear(second) * weight);
            };
            s.pixels[p] = argb(mix(red(a), red(b)), mix(green(a), green(b)), mix(blue(a), blue(b)));
        }
    }
    release(s.secondary);
    release(s.secondaryValid);
    return 1;
}

int32_t sphere_stitcher_needs_fill(const SphereStitcher* stitcher) {
    if (!stitcher || stitcher->covered.empty()) return 0;
    const SphereStitcher& s = *stitcher;
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            if (!s.covered[static_cast<size_t>(y) * s.width + x] && s.labels[s.lowIndex(x, y)] >= 0) {
                return 1;
            }
        }
    }
    return 0;
}

int32_t sphere_stitcher_fill(SphereStitcher* stitcher, int32_t frame, const SphereImage* image) {
    if (!stitcher || !image || !stitcher->hasFrame(frame) || stitcher->covered.empty()) return 0;
    SphereStitcher& s = *stitcher;
    const Lens& lens = s.lenses[frame];
    const bool neutral = s.vignette.neutral();
    const auto& d = s.directions;
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            const size_t p = static_cast<size_t>(y) * s.width + x;
            Pixel at;
            if (s.covered[p] ||
                !lens.project(d.latCos[y] * d.lonCos[x], d.latCos[y] * d.lonSin[x], d.latSin[y],
                              *image, at)) {
                continue;
            }
            const float radial = neutral ? 1.0f : s.vignette.inverseGain(lens.rSquared(at));
            s.pixels[p] = applyGain(sample(*image, at.u, at.v), s.gains[frame], radial);
            s.covered[p] = 1;
        }
    }
    return 1;
}

int32_t sphere_stitcher_finish(SphereStitcher* stitcher, SphereStitchStats* out_stats) {
    if (!stitcher || !out_stats || stitcher->covered.empty()) return 0;
    SphereStitcher& s = *stitcher;
    try {
        SphereStitchStats stats{};
        stats.vignette_c1 = s.vignette.c1;
        stats.vignette_c2 = s.vignette.c2;
        stats.seam_flow_active_pixels = s.flowPixels;
        correctLowFrequencies(s);
        stats.micro_holes_filled =
            sphere_fill_micro_holes(s.pixels.data(), s.covered.data(), s.width, s.height);
        size_t coveredPixels = 0;
        for (uint8_t c : s.covered) coveredPixels += c != 0;
        stats.coverage_percent = 100.0 * static_cast<double>(coveredPixels) /
            static_cast<double>(s.covered.size());
        stats.nadir_patched_pixels = sphere_patch_nadir(
            s.pixels.data(), s.covered.data(), s.width, s.height, &stats.nadir_patch_degrees);
        if (stats.nadir_patched_pixels <= 0) stats.nadir_patch_degrees = 0.0;
        *out_stats = stats;
        return 1;
    } catch (const std::bad_alloc&) {
        return 0;
    }
}

uint8_t* sphere_stitcher_encode_jpeg(
    const SphereStitcher* stitcher, int32_t quality, int32_t* out_length) {
    if (!stitcher || !out_length || stitcher->pixels.empty()) return nullptr;
    const SphereStitcher& s = *stitcher;
    try {
        std::vector<uint8_t> rgb;
        rgb.reserve(s.pixels.size() * 3);
        for (uint32_t c : s.pixels) {
            rgb.push_back(static_cast<uint8_t>(red(c)));
            rgb.push_back(static_cast<uint8_t>(green(c)));
            rgb.push_back(static_cast<uint8_t>(blue(c)));
        }
        std::vector<uint8_t> jpeg;
        jpeg.reserve(s.pixels.size() / 2);
        const auto append = [](void* context, void* data, int size) {
            auto* out = static_cast<std::vector<uint8_t>*>(context);
            const auto* bytes = static_cast<const uint8_t*>(data);
            out->insert(out->end(), bytes, bytes + size);
        };
        if (!stbi_write_jpg_to_func(append, &jpeg, s.width, s.height, 3, rgb.data(), quality)) {
            return nullptr;
        }
        auto* buffer = static_cast<uint8_t*>(std::malloc(jpeg.size()));
        if (!buffer) return nullptr;
        std::memcpy(buffer, jpeg.data(), jpeg.size());
        *out_length = static_cast<int32_t>(jpeg.size());
        return buffer;
    } catch (const std::bad_alloc&) {
        return nullptr;
    }
}

void sphere_buffer_free(uint8_t* buffer) { std::free(buffer); }

}  // extern "C"
