#include "sphere_core.h"
#include "sphere_internal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <queue>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

inline float srgbByteToLinear(int b) {
    float c = static_cast<float>(b) / 255.0f;
    return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

inline int linearToSrgbByte(float lin) {
    float clamped = std::clamp(lin, 0.0f, 1.0f);
    float srgb = (clamped <= 0.0031308f)
        ? (clamped * 12.92f)
        : (1.055f * std::pow(clamped, 1.0f / 2.4f) - 0.055f);
    int v = static_cast<int>(std::lround(srgb * 255.0f));
    return std::clamp(v, 0, 255);
}

const std::array<float, 256>& srgbLut() {
    static const std::array<float, 256> lut = []() {
        std::array<float, 256> t{};
        for (int i = 0; i < 256; ++i) t[i] = srgbByteToLinear(i);
        return t;
    }();
    return lut;
}

inline float colorDistance(uint32_t a, uint32_t b) {
    float dr = static_cast<float>(static_cast<int>((a >> 16) & 0xff) - static_cast<int>((b >> 16) & 0xff)) / 255.0f;
    float dg = static_cast<float>(static_cast<int>((a >> 8) & 0xff) - static_cast<int>((b >> 8) & 0xff)) / 255.0f;
    float db = static_cast<float>(static_cast<int>(a & 0xff) - static_cast<int>(b & 0xff)) / 255.0f;
    return std::sqrt(dr * dr + dg * dg + db * db);
}

// ============================================================================
// 1. Graph-Cut α-Expansion (Dinic Min-Cut / Max-Flow + 360° horizontal wrap)
// ============================================================================

struct DinicEdge {
    int to;
    int rev;
    float cap;
};

class Dinic {
public:
    explicit Dinic(int n) : adj_(n), level_(n), ptr_(n) {}

    void addEdge(int u, int v, float cap) {
        if (cap <= 1e-7f) return;
        DinicEdge a{v, static_cast<int>(adj_[v].size()), cap};
        DinicEdge b{u, static_cast<int>(adj_[u].size()), 0.0f};
        adj_[u].push_back(a);
        adj_[v].push_back(b);
    }

    void addUndirectedEdge(int u, int v, float cap) {
        if (cap <= 1e-7f) return;
        DinicEdge a{v, static_cast<int>(adj_[v].size()), cap};
        DinicEdge b{u, static_cast<int>(adj_[u].size()), cap};
        adj_[u].push_back(a);
        adj_[v].push_back(b);
    }

    void maxFlow(int s, int t) {
        while (bfs(s, t)) {
            std::fill(ptr_.begin(), ptr_.end(), 0);
            while (dfs(s, t, 1e9f) > 1e-6f) {}
        }
    }

    bool inSourceSet(int u) const { return level_[u] >= 0; }

private:
    bool bfs(int s, int t) {
        std::fill(level_.begin(), level_.end(), -1);
        std::queue<int> q;
        level_[s] = 0;
        q.push(s);
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            for (const auto& e : adj_[u]) {
                if (e.cap > 1e-6f && level_[e.to] < 0) {
                    level_[e.to] = level_[u] + 1;
                    q.push(e.to);
                }
            }
        }
        return level_[t] >= 0;
    }

    float dfs(int u, int t, float pushed) {
        if (u == t || pushed <= 1e-6f) return pushed;
        for (int& cid = ptr_[u]; cid < static_cast<int>(adj_[u].size()); ++cid) {
            auto& e = adj_[u][cid];
            if (e.cap <= 1e-6f || level_[e.to] != level_[u] + 1) continue;
            float tr = dfs(e.to, t, std::min(pushed, e.cap));
            if (tr > 1e-6f) {
                e.cap -= tr;
                adj_[e.to][e.rev].cap += tr;
                return tr;
            }
        }
        return 0.0f;
    }

    std::vector<std::vector<DinicEdge>> adj_;
    std::vector<int> level_;
    std::vector<int> ptr_;
};

// ============================================================================
// 2. Spherical Multi-Band Pyramid (Normalized Convolution + Polar Reflection)
// ============================================================================

inline int sampleSphericalIndex(int x, int y, int w, int h) {
    int sy = y;
    int sx = x;
    if (sy < 0) {
        sy = std::min(h - 1, -sy - 1);
        sx += w / 2;
    } else if (sy >= h) {
        sy = std::max(0, 2 * h - 1 - sy);
        sx += w / 2;
    }
    sx %= w;
    if (sx < 0) sx += w;
    return sy * w + sx;
}

std::vector<float> downsampleSpherical(const std::vector<float>& src, int w, int h, int dstW, int dstH) {
    static constexpr float k[5] = {0.0625f, 0.25f, 0.375f, 0.25f, 0.0625f};
    std::vector<float> tmp(static_cast<size_t>(dstW) * h, 0.0f);
    for (int y = 0; y < h; ++y) {
        int row = y * w;
        int dRow = y * dstW;
        for (int dx = 0; dx < dstW; ++dx) {
            int cx = dx * 2;
            float acc = 0.0f;
            for (int t = -2; t <= 2; ++t) {
                int sx = (cx + t) % w;
                if (sx < 0) sx += w;
                acc += src[row + sx] * k[t + 2];
            }
            tmp[dRow + dx] = acc;
        }
    }
    std::vector<float> dst(static_cast<size_t>(dstW) * dstH, 0.0f);
    for (int dy = 0; dy < dstH; ++dy) {
        int cy = dy * 2;
        int dRow = dy * dstW;
        for (int dx = 0; dx < dstW; ++dx) {
            float acc = 0.0f;
            for (int t = -2; t <= 2; ++t) {
                int idx = sampleSphericalIndex(dx, cy + t, dstW, h);
                acc += tmp[idx] * k[t + 2];
            }
            dst[dRow + dx] = acc;
        }
    }
    return dst;
}

std::vector<float> upsampleSpherical(const std::vector<float>& src, int w, int h, int dstW, int dstH) {
    std::vector<float> dst(static_cast<size_t>(dstW) * dstH, 0.0f);
    float sxRatio = static_cast<float>(w) / static_cast<float>(dstW);
    float syRatio = static_cast<float>(h) / static_cast<float>(dstH);
    for (int y = 0; y < dstH; ++y) {
        float fy = (y + 0.5f) * syRatio - 0.5f;
        int y0 = static_cast<int>(std::floor(fy));
        float ty = fy - static_cast<float>(y0);
        int dRow = y * dstW;
        for (int x = 0; x < dstW; ++x) {
            float fx = (x + 0.5f) * sxRatio - 0.5f;
            int x0 = static_cast<int>(std::floor(fx));
            float tx = fx - static_cast<float>(x0);

            int p00 = sampleSphericalIndex(x0, y0, w, h);
            int p10 = sampleSphericalIndex(x0 + 1, y0, w, h);
            int p01 = sampleSphericalIndex(x0, y0 + 1, w, h);
            int p11 = sampleSphericalIndex(x0 + 1, y0 + 1, w, h);

            float top = src[p00] * (1.0f - tx) + src[p10] * tx;
            float bot = src[p01] * (1.0f - tx) + src[p11] * tx;
            dst[dRow + x] = top * (1.0f - ty) + bot * ty;
        }
    }
    return dst;
}

// ============================================================================
// 3. SO(3) Math: Vec3, Quaternion, TRIAD, Jacobi 4x4, Cholesky, Joint Focal BA
// ============================================================================

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalized() const {
        double n = norm();
        if (n < 1e-15) return {0.0, 0.0, -1.0};
        return {x / n, y / n, z / n};
    }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
};

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
    Quat normalized() const {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-15) return {1.0, 0.0, 0.0, 0.0};
        return {w / n, x / n, y / n, z / n};
    }
    Quat conjugate() const { return {w, -x, -y, -z}; }
    Quat multiply(const Quat& o) const {
        return Quat{
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w
        }.normalized();
    }
    Vec3 rotate(const Vec3& v) const {
        Vec3 t{2.0 * (y * v.z - z * v.y), 2.0 * (z * v.x - x * v.z), 2.0 * (x * v.y - y * v.x)};
        return {
            v.x + w * t.x + y * t.z - z * t.y,
            v.y + w * t.y + z * t.x - x * t.z,
            v.z + w * t.z + x * t.y - y * t.x
        };
    }
};

Quat expRotation(double wx, double wy, double wz) {
    double theta = std::sqrt(wx * wx + wy * wy + wz * wz);
    if (theta < 1e-10) return Quat{1.0, 0.5 * wx, 0.5 * wy, 0.5 * wz}.normalized();
    double half = 0.5 * theta;
    double s = std::sin(half) / theta;
    return Quat{std::cos(half), wx * s, wy * s, wz * s}.normalized();
}

Vec3 logRotation(const Quat& qIn) {
    Quat q = (qIn.w < 0.0) ? Quat{-qIn.w, -qIn.x, -qIn.y, -qIn.z} : qIn;
    double vNorm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vNorm < 1e-10) return {2.0 * q.x, 2.0 * q.y, 2.0 * q.z};
    double scale = 2.0 * std::atan2(vNorm, q.w) / vNorm;
    return {q.x * scale, q.y * scale, q.z * scale};
}

Quat rotMatToQuat(
    double r00, double r01, double r02,
    double r10, double r11, double r12,
    double r20, double r21, double r22) {
    double tr = r00 + r11 + r22;
    if (tr > 0.0) {
        double s = 2.0 * std::sqrt(1.0 + tr);
        return Quat{0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s}.normalized();
    } else if (r00 > r11 && r00 > r22) {
        double s = 2.0 * std::sqrt(std::max(1e-12, 1.0 + r00 - r11 - r22));
        return Quat{(r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s}.normalized();
    } else if (r11 > r22) {
        double s = 2.0 * std::sqrt(std::max(1e-12, 1.0 + r11 - r00 - r22));
        return Quat{(r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s}.normalized();
    } else {
        double s = 2.0 * std::sqrt(std::max(1e-12, 1.0 + r22 - r00 - r11));
        return Quat{(r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s}.normalized();
    }
}

bool triadRotation(const Vec3& a0, const Vec3& a1, const Vec3& b0, const Vec3& b1, Quat& out) {
    Vec3 e1 = a0.normalized();
    Vec3 e2Raw = e1.cross(a1);
    double e2Norm = e2Raw.norm();
    if (e2Norm < 1e-6) return false;
    Vec3 e2{e2Raw.x / e2Norm, e2Raw.y / e2Norm, e2Raw.z / e2Norm};
    Vec3 e3 = e1.cross(e2);

    Vec3 f1 = b0.normalized();
    Vec3 f2Raw = f1.cross(b1);
    double f2Norm = f2Raw.norm();
    if (f2Norm < 1e-6) return false;
    Vec3 f2{f2Raw.x / f2Norm, f2Raw.y / f2Norm, f2Raw.z / f2Norm};
    Vec3 f3 = f1.cross(f2);

    out = rotMatToQuat(
        f1.x * e1.x + f2.x * e2.x + f3.x * e3.x,
        f1.x * e1.y + f2.x * e2.y + f3.x * e3.y,
        f1.x * e1.z + f2.x * e2.z + f3.x * e3.z,
        f1.y * e1.x + f2.y * e2.x + f3.y * e3.x,
        f1.y * e1.y + f2.y * e2.y + f3.y * e3.y,
        f1.y * e1.z + f2.y * e2.z + f3.y * e3.z,
        f1.z * e1.x + f2.z * e2.x + f3.z * e3.x,
        f1.z * e1.y + f2.z * e2.y + f3.z * e3.y,
        f1.z * e1.z + f2.z * e2.z + f3.z * e3.z);
    return true;
}

Quat wahbaJacobi(const std::vector<Vec3>& from, const std::vector<Vec3>& to, const std::vector<int>& indices) {
    double s[3][3] = {};
    for (int idx : indices) {
        const Vec3& a = from[idx];
        const Vec3& b = to[idx];
        s[0][0] += b.x * a.x; s[0][1] += b.x * a.y; s[0][2] += b.x * a.z;
        s[1][0] += b.y * a.x; s[1][1] += b.y * a.y; s[1][2] += b.y * a.z;
        s[2][0] += b.z * a.x; s[2][1] += b.z * a.y; s[2][2] += b.z * a.z;
    }
    double tr = s[0][0] + s[1][1] + s[2][2];
    double z0 = s[2][1] - s[1][2];
    double z1 = s[0][2] - s[2][0];
    double z2 = s[1][0] - s[0][1];
    double a[4][4] = {
        {tr, z0, z1, z2},
        {z0, s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[0][2] + s[2][0]},
        {z1, s[0][1] + s[1][0], -s[0][0] + s[1][1] - s[2][2], s[1][2] + s[2][1]},
        {z2, s[0][2] + s[2][0], s[1][2] + s[2][1], -s[0][0] - s[1][1] + s[2][2]}
    };
    double v[4][4] = {
        {1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}
    };
    for (int sweep = 0; sweep < 24; ++sweep) {
        int p = 0, q = 1;
        double maxOff = std::abs(a[0][1]);
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                double m = std::abs(a[i][j]);
                if (m > maxOff) { maxOff = m; p = i; q = j; }
            }
        }
        if (maxOff < 1e-12) break;
        double app = a[p][p], aqq = a[q][q], apq = a[p][q];
        double tau = (aqq - app) / (2.0 * apq);
        double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        double c = 1.0 / std::sqrt(1.0 + t * t);
        double sn = t * c;
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (int k = 0; k < 4; ++k) {
            if (k != p && k != q) {
                double akp = a[k][p], akq = a[k][q];
                a[k][p] = c * akp - sn * akq; a[p][k] = a[k][p];
                a[k][q] = sn * akp + c * akq; a[q][k] = a[k][q];
            }
            double vkp = v[k][p], vkq = v[k][q];
            v[k][p] = c * vkp - sn * vkq;
            v[k][q] = sn * vkp + c * vkq;
        }
    }
    int bestCol = 0;
    for (int c = 1; c < 4; ++c) {
        if (a[c][c] > a[bestCol][bestCol]) bestCol = c;
    }
    return Quat{v[0][bestCol], v[1][bestCol], v[2][bestCol], v[3][bestCol]}.normalized();
}

bool solveCholesky(const std::vector<double>& aFlat, const std::vector<double>& b, int n, std::vector<double>& x) {
    std::vector<double> l(static_cast<size_t>(n) * n, 0.0);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = aFlat[static_cast<size_t>(i) * n + j];
            for (int k = 0; k < j; ++k) {
                sum -= l[static_cast<size_t>(i) * n + k] * l[static_cast<size_t>(j) * n + k];
            }
            if (i == j) {
                if (sum <= 1e-14 || !std::isfinite(sum)) return false;
                l[static_cast<size_t>(i) * n + j] = std::sqrt(sum);
            } else {
                l[static_cast<size_t>(i) * n + j] = sum / l[static_cast<size_t>(j) * n + j];
            }
        }
    }
    std::vector<double> y(n, 0.0);
    for (int i = 0; i < n; ++i) {
        double sum = b[i];
        for (int k = 0; k < i; ++k) sum -= l[static_cast<size_t>(i) * n + k] * y[k];
        y[i] = sum / l[static_cast<size_t>(i) * n + i];
    }
    x.assign(n, 0.0);
    for (int i = n - 1; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < n; ++k) sum -= l[static_cast<size_t>(k) * n + i] * x[k];
        x[i] = sum / l[static_cast<size_t>(i) * n + i];
    }
    return true;
}

inline Vec3 scaleBearing(const Vec3& v, double fScale) {
    if (std::abs(fScale - 1.0) < 1e-12) return v;
    return Vec3{v.x / fScale, v.y / fScale, v.z}.normalized();
}

inline Vec3 dBearingDLogFocal(const Vec3& d) {
    double dz2 = d.z * d.z;
    double xy2 = d.x * d.x + d.y * d.y;
    return {-d.x * dz2, -d.y * dz2, d.z * xy2};
}

}  // namespace

struct SphereMultiBandHandle {
    int width;
    int height;
    int levels;
    std::vector<int> levelW;
    std::vector<int> levelH;
    std::vector<std::vector<float>> accR;
    std::vector<std::vector<float>> accG;
    std::vector<std::vector<float>> accB;
    std::vector<std::vector<float>> accW;
};

extern "C" {

void sphere_distort_point(
    double xu, double yu,
    double k1, double k2, double k3, double p1, double p2,
    double* out_xd, double* out_yd) {
    if (!out_xd || !out_yd) return;
    double r2 = xu * xu + yu * yu;
    double r4 = r2 * r2;
    double r6 = r4 * r2;
    double rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
    double dx = 2.0 * p1 * xu * yu + p2 * (r2 + 2.0 * xu * xu);
    double dy = p1 * (r2 + 2.0 * yu * yu) + 2.0 * p2 * xu * yu;
    *out_xd = xu * rad + dx;
    *out_yd = yu * rad + dy;
}

void sphere_undistort_point(
    double xd, double yd,
    double k1, double k2, double k3, double p1, double p2,
    double* out_xu, double* out_yu) {
    if (!out_xu || !out_yu) return;
    double x = xd;
    double y = yd;
    for (int iter = 0; iter < 6; ++iter) {
        double r2 = x * x + y * y;
        double r4 = r2 * r2;
        double r6 = r4 * r2;
        double rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        if (std::abs(rad) < 1e-6) break;
        double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (xd - dx) / rad;
        y = (yd - dy) / rad;
    }
    *out_xu = x;
    *out_yu = y;
}

const char* sphere_core_version(void) {
    return "sphere_360_cpp17_v2.0_zero_opencv";
}

// ============================================================================
// 4. Multi-scale FAST-9 + Harris + rBRIEF (Rublee et al., ICCV 2011)
// ============================================================================

}  // extern "C"

namespace {

struct BriefPair {
    int8_t x1, y1, x2, y2;
};

const std::array<BriefPair, 256>& briefPattern() {
    static const std::array<BriefPair, 256> pat = []() {
        std::array<BriefPair, 256> p{};
        uint64_t rng = 0x9E3779B97F4A7C15ULL;
        auto nextCoord = [&]() -> int8_t {
            // Sum of 3 uniforms approximates Gaussian inside [-12, 12].
            int acc = 0;
            for (int k = 0; k < 3; ++k) {
                rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
                acc += static_cast<int>((rng >> 33) % 9) - 4;
            }
            return static_cast<int8_t>(std::clamp(acc, -12, 12));
        };
        for (int i = 0; i < 256; ++i) {
            int8_t x1 = nextCoord(), y1 = nextCoord();
            int8_t x2 = nextCoord(), y2 = nextCoord();
            if (x1 == x2 && y1 == y2) x2 = static_cast<int8_t>(x2 < 12 ? x2 + 1 : x2 - 1);
            p[i] = {x1, y1, x2, y2};
        }
        return p;
    }();
    return pat;
}

std::vector<uint8_t> resizeGrayBilinear(
    const uint8_t* src, int sw, int sh, int dw, int dh) {
    std::vector<uint8_t> dst(static_cast<size_t>(dw) * dh);
    float rx = static_cast<float>(sw) / static_cast<float>(dw);
    float ry = static_cast<float>(sh) / static_cast<float>(dh);
    for (int y = 0; y < dh; ++y) {
        float fy = (y + 0.5f) * ry - 0.5f;
        int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, sh - 1);
        int y1 = std::min(sh - 1, y0 + 1);
        float ty = std::clamp(fy - y0, 0.0f, 1.0f);
        int dRow = y * dw;
        for (int x = 0; x < dw; ++x) {
            float fx = (x + 0.5f) * rx - 0.5f;
            int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, sw - 1);
            int x1 = std::min(sw - 1, x0 + 1);
            float tx = std::clamp(fx - x0, 0.0f, 1.0f);
            float v00 = src[y0 * sw + x0];
            float v10 = src[y0 * sw + x1];
            float v01 = src[y1 * sw + x0];
            float v11 = src[y1 * sw + x1];
            float val = (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) +
                        (v01 * (1.0f - tx) + v11 * tx) * ty;
            dst[dRow + x] = static_cast<uint8_t>(std::clamp(static_cast<int>(val + 0.5f), 0, 255));
        }
    }
    return dst;
}

std::vector<uint8_t> boxBlur5x5(const uint8_t* src, int w, int h) {
    std::vector<uint16_t> tmp(static_cast<size_t>(w) * h, 0);
    for (int y = 0; y < h; ++y) {
        int row = y * w;
        for (int x = 0; x < w; ++x) {
            int sum = 0;
            for (int dx = -2; dx <= 2; ++dx) {
                sum += src[row + std::clamp(x + dx, 0, w - 1)];
            }
            tmp[row + x] = static_cast<uint16_t>(sum);
        }
    }
    std::vector<uint8_t> out(static_cast<size_t>(w) * h, 0);
    for (int y = 0; y < h; ++y) {
        int row = y * w;
        for (int x = 0; x < w; ++x) {
            int sum = 0;
            for (int dy = -2; dy <= 2; ++dy) {
                sum += tmp[std::clamp(y + dy, 0, h - 1) * w + x];
            }
            out[row + x] = static_cast<uint8_t>((sum + 12) / 25);
        }
    }
    return out;
}

inline int fast9Score(const uint8_t* img, int w, int x, int y, int thresh) {
    static constexpr int cx[16] = {0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3, -3, -3, -2, -1};
    static constexpr int cy[16] = {-3, -3, -2, -1, 0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3};
    int center = img[y * w + x];
    int hi = center + thresh;
    int lo = center - thresh;

    // Quick cardinal pre-reject (1, 5, 9, 13 -> indices 0, 4, 8, 12)
    int c0 = img[(y - 3) * w + x];
    int c4 = img[y * w + (x + 3)];
    int c8 = img[(y + 3) * w + x];
    int c12 = img[y * w + (x - 3)];
    int countHi = (c0 > hi) + (c4 > hi) + (c8 > hi) + (c12 > hi);
    int countLo = (c0 < lo) + (c4 < lo) + (c8 < lo) + (c12 < lo);
    if (countHi < 2 && countLo < 2) return 0;

    int vals[16];
    for (int i = 0; i < 16; ++i) vals[i] = img[(y + cy[i]) * w + (x + cx[i])];

    int runHi = 0, maxHi = 0;
    int runLo = 0, maxLo = 0;
    for (int i = 0; i < 24; ++i) {
        int v = vals[i & 15];
        if (v > hi) { if (++runHi > maxHi) maxHi = runHi; } else { runHi = 0; }
        if (v < lo) { if (++runLo > maxLo) maxLo = runLo; } else { runLo = 0; }
    }
    if (maxHi < 9 && maxLo < 9) return 0;

    int score = 0;
    for (int i = 0; i < 16; ++i) score += std::abs(vals[i] - center);
    return score;
}

inline float harrisResponse(const uint8_t* img, int w, int x, int y) {
    float sxx = 0.0f, syy = 0.0f, sxy = 0.0f;
    for (int dy = -2; dy <= 2; ++dy) {
        int r = (y + dy) * w;
        int ru = (y + dy - 1) * w;
        int rd = (y + dy + 1) * w;
        for (int dx = -2; dx <= 2; ++dx) {
            int xx = x + dx;
            float gx = static_cast<float>(img[r + xx + 1]) - static_cast<float>(img[r + xx - 1]);
            float gy = static_cast<float>(img[rd + xx]) - static_cast<float>(img[ru + xx]);
            sxx += gx * gx;
            syy += gy * gy;
            sxy += gx * gy;
        }
    }
    float det = sxx * syy - sxy * sxy;
    float tr = sxx + syy;
    return det - 0.04f * tr * tr;
}

inline float intensityCentroidAngle(const uint8_t* img, int w, int x, int y) {
    float m10 = 0.0f, m01 = 0.0f;
    for (int dy = -12; dy <= 12; ++dy) {
        int r = (y + dy) * w;
        int maxDx = static_cast<int>(std::sqrt(144 - dy * dy));
        for (int dx = -maxDx; dx <= maxDx; ++dx) {
            float v = static_cast<float>(img[r + x + dx]);
            m10 += dx * v;
            m01 += dy * v;
        }
    }
    return std::atan2(m01, m10);
}

inline int popcount64(uint64_t v) {
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_popcountll(v);
#else
    int c = 0;
    while (v) { v &= (v - 1); ++c; }
    return c;
#endif
}

inline float sampleBilinearWrap(const std::vector<float>& img, int w, int h, float x, float y) {
    float sx = std::fmod(x, static_cast<float>(w));
    if (sx < 0.0f) sx += w;
    float sy = std::clamp(y, 0.0f, static_cast<float>(h - 1));
    int x0 = static_cast<int>(sx) % w;
    int x1 = (x0 + 1) % w;
    int y0 = std::clamp(static_cast<int>(sy), 0, h - 1);
    int y1 = std::min(h - 1, y0 + 1);
    float fx = sx - static_cast<int>(sx);
    float fy = sy - y0;
    float v00 = img[y0 * w + x0];
    float v10 = img[y0 * w + x1];
    float v01 = img[y1 * w + x0];
    float v11 = img[y1 * w + x1];
    return (v00 * (1.0f - fx) + v10 * fx) * (1.0f - fy) +
           (v01 * (1.0f - fx) + v11 * fx) * fy;
}

std::vector<float> smoothFlowField(const std::vector<float>& src, int w, int h, int iterations) {
    std::vector<float> cur = src;
    std::vector<float> tmp(src.size(), 0.0f);
    for (int it = 0; it < iterations; ++it) {
        for (int y = 0; y < h; ++y) {
            int row = y * w;
            for (int x = 0; x < w; ++x) {
                int xl = (x == 0) ? (w - 1) : (x - 1);
                int xr = (x == w - 1) ? 0 : (x + 1);
                tmp[row + x] = 0.25f * cur[row + xl] + 0.5f * cur[row + x] + 0.25f * cur[row + xr];
            }
        }
        for (int y = 0; y < h; ++y) {
            int row = y * w;
            int up = std::max(0, y - 1) * w;
            int dn = std::min(h - 1, y + 1) * w;
            for (int x = 0; x < w; ++x) {
                cur[row + x] = 0.25f * tmp[up + x] + 0.5f * tmp[row + x] + 0.25f * tmp[dn + x];
            }
        }
    }
    return cur;
}

}  // namespace

extern "C" {

int32_t sphere_extract_features(
    const uint8_t* gray,
    int32_t width,
    int32_t height,
    int32_t max_features,
    int32_t grid_buckets,
    float* out_xy,
    uint8_t* out_desc_32b) {
    if (!gray || !out_xy || !out_desc_32b || width < 40 || height < 40 || max_features <= 0) {
        return 0;
    }

    struct Keypoint {
        float x;
        float y;
        float response;
        std::array<uint8_t, 32> desc;
    };

    const auto& pat = briefPattern();
    constexpr float kScales[4] = {1.0f, 0.8f, 0.64f, 0.512f};
    std::vector<Keypoint> allKps;
    allKps.reserve(static_cast<size_t>(max_features) * 3);

    for (float scale : kScales) {
        int sw = static_cast<int>(std::lround(width * scale));
        int sh = static_cast<int>(std::lround(height * scale));
        if (sw < 40 || sh < 40) break;

        std::vector<uint8_t> scaled;
        const uint8_t* levelImg = gray;
        if (scale < 0.999f) {
            scaled = resizeGrayBilinear(gray, width, height, sw, sh);
            levelImg = scaled.data();
        }
        auto blurred = boxBlur5x5(levelImg, sw, sh);

        const int margin = 16;
        std::vector<int> scores(static_cast<size_t>(sw) * sh, 0);
        int rawCount = 0;
        for (int thresh : {18, 10}) {
            rawCount = 0;
            std::fill(scores.begin(), scores.end(), 0);
            for (int y = margin; y < sh - margin; ++y) {
                int row = y * sw;
                for (int x = margin; x < sw - margin; ++x) {
                    int sc = fast9Score(levelImg, sw, x, y, thresh);
                    if (sc > 0) {
                        scores[row + x] = sc;
                        rawCount++;
                    }
                }
            }
            if (rawCount >= 180) break;
        }
        if (rawCount == 0) continue;

        const float invScale = 1.0f / scale;
        for (int y = margin; y < sh - margin; ++y) {
            int row = y * sw;
            for (int x = margin; x < sw - margin; ++x) {
                int sc = scores[row + x];
                if (sc == 0) continue;
                // 3x3 Non-Maximum Suppression
                bool isMax = true;
                for (int dy = -1; dy <= 1 && isMax; ++dy) {
                    int nr = (y + dy) * sw;
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        if (scores[nr + x + dx] > sc) { isMax = false; break; }
                    }
                }
                if (!isMax) continue;

                float hr = harrisResponse(levelImg, sw, x, y);
                if (hr <= 0.0f) continue;

                float angle = intensityCentroidAngle(blurred.data(), sw, x, y);
                float ca = std::cos(angle);
                float sa = std::sin(angle);

                Keypoint kp{};
                kp.x = x * invScale;
                kp.y = y * invScale;
                kp.response = hr;
                kp.desc.fill(0);

                for (int bit = 0; bit < 256; ++bit) {
                    const auto& bp = pat[bit];
                    int rx1 = std::clamp(x + static_cast<int>(std::lround(bp.x1 * ca - bp.y1 * sa)), 0, sw - 1);
                    int ry1 = std::clamp(y + static_cast<int>(std::lround(bp.x1 * sa + bp.y1 * ca)), 0, sh - 1);
                    int rx2 = std::clamp(x + static_cast<int>(std::lround(bp.x2 * ca - bp.y2 * sa)), 0, sw - 1);
                    int ry2 = std::clamp(y + static_cast<int>(std::lround(bp.x2 * sa + bp.y2 * ca)), 0, sh - 1);
                    if (blurred[ry1 * sw + rx1] < blurred[ry2 * sw + rx2]) {
                        kp.desc[bit >> 3] |= static_cast<uint8_t>(1u << (bit & 7));
                    }
                }
                allKps.push_back(kp);
            }
        }
    }

    if (allKps.empty()) return 0;

    // Spatial Grid Bucketing (grid x grid cells)
    int grid = std::max(1, grid_buckets);
    int perCellCap = std::max(4, max_features / (grid * grid));
    std::vector<std::vector<size_t>> buckets(static_cast<size_t>(grid) * grid);
    for (size_t i = 0; i < allKps.size(); ++i) {
        int cx = std::clamp(static_cast<int>((allKps[i].x / width) * grid), 0, grid - 1);
        int cy = std::clamp(static_cast<int>((allKps[i].y / height) * grid), 0, grid - 1);
        buckets[cy * grid + cx].push_back(i);
    }

    std::vector<size_t> selected;
    selected.reserve(static_cast<size_t>(max_features));
    for (auto& cell : buckets) {
        if (cell.empty()) continue;
        std::sort(cell.begin(), cell.end(), [&](size_t a, size_t b) {
            return allKps[a].response > allKps[b].response;
        });
        size_t take = std::min(cell.size(), static_cast<size_t>(perCellCap));
        for (size_t k = 0; k < take; ++k) selected.push_back(cell[k]);
    }
    if (static_cast<int>(selected.size()) > max_features) {
        std::sort(selected.begin(), selected.end(), [&](size_t a, size_t b) {
            return allKps[a].response > allKps[b].response;
        });
        selected.resize(static_cast<size_t>(max_features));
    }

    for (size_t i = 0; i < selected.size(); ++i) {
        const auto& kp = allKps[selected[i]];
        out_xy[i * 2] = kp.x;
        out_xy[i * 2 + 1] = kp.y;
        std::memcpy(out_desc_32b + i * 32, kp.desc.data(), 32);
    }
    return static_cast<int32_t>(selected.size());
}

int32_t sphere_match_in_window(
    int32_t count_a,
    const uint8_t* desc_a_32b,
    const double* dir_a_xyz,
    int32_t count_b,
    const uint8_t* desc_b_32b,
    const double* dir_b_xyz,
    double max_elevation_deg,
    double max_azimuth_deg,
    float ratio_test,
    int32_t max_hamming,
    int32_t* out_idx_a,
    int32_t* out_idx_b) {
    if (count_a <= 0 || count_b <= 0 || !desc_a_32b || !dir_a_xyz || !desc_b_32b || !dir_b_xyz ||
        !out_idx_a || !out_idx_b) {
        return 0;
    }
    struct Feature {
        uint64_t desc[4];
        Vec3 dir;
        double elevation, azimuth, horizontal;
    };
    const auto load = [](int32_t count, const uint8_t* desc, const double* dirs) {
        std::vector<Feature> out(static_cast<size_t>(count));
        for (int32_t i = 0; i < count; ++i) {
            Feature& f = out[i];
            std::memcpy(f.desc, desc + static_cast<size_t>(i) * 32, 32);
            f.dir = Vec3{dirs[i * 3], dirs[i * 3 + 1], dirs[i * 3 + 2]}.normalized();
            f.elevation = std::asin(std::clamp(f.dir.z, -1.0, 1.0));
            f.azimuth = std::atan2(f.dir.y, f.dir.x);
            f.horizontal = std::cos(f.elevation);
        }
        return out;
    };
    const auto a = load(count_a, desc_a_32b, dir_a_xyz);
    const auto b = load(count_b, desc_b_32b, dir_b_xyz);
    const double maxElevation = max_elevation_deg * kPi / 180.0;
    const double maxAzimuth = max_azimuth_deg * kPi / 180.0;
    const double samePoint = std::cos(0.5 * kPi / 180.0);
    constexpr int kNone = 257;

    std::vector<int> distances(static_cast<size_t>(count_b));
    std::vector<int> bestForB(static_cast<size_t>(count_b), kNone);
    std::vector<int32_t> ownerOfB(static_cast<size_t>(count_b), -1);
    std::vector<int32_t> choice(static_cast<size_t>(count_a), -1);
    for (int32_t i = 0; i < count_a; ++i) {
        int best = kNone;
        int32_t bestJ = -1;
        for (int32_t j = 0; j < count_b; ++j) {
            distances[j] = kNone;
            if (std::abs(a[i].elevation - b[j].elevation) > maxElevation) continue;
            const double turn = std::remainder(a[i].azimuth - b[j].azimuth, 2.0 * kPi);
            if (std::abs(turn) * a[i].horizontal > maxAzimuth) continue;
            const uint64_t* da = a[i].desc;
            const uint64_t* db = b[j].desc;
            const int d = popcount64(da[0] ^ db[0]) + popcount64(da[1] ^ db[1]) +
                popcount64(da[2] ^ db[2]) + popcount64(da[3] ^ db[3]);
            distances[j] = d;
            if (d < best) {
                best = d;
                bestJ = j;
            }
            if (d < bestForB[j]) {
                bestForB[j] = d;
                ownerOfB[j] = i;
            }
        }
        if (bestJ < 0 || best > max_hamming) continue;
        int second = kNone;
        for (int32_t j = 0; j < count_b; ++j) {
            if (distances[j] < second && b[j].dir.dot(b[bestJ].dir) < samePoint) second = distances[j];
        }
        if (static_cast<float>(best) < ratio_test * static_cast<float>(second)) choice[i] = bestJ;
    }
    int32_t count = 0;
    for (int32_t i = 0; i < count_a; ++i) {
        if (choice[i] < 0 || ownerOfB[choice[i]] != i) continue;
        out_idx_a[count] = i;
        out_idx_b[count] = choice[i];
        ++count;
    }
    return count;
}

int32_t sphere_estimate_seam_flow(
    const uint8_t* primary_luma,
    const uint8_t* secondary_luma,
    const uint8_t* in_band,
    int32_t width,
    int32_t height,
    float max_flow_px,
    float* out_dx,
    float* out_dy,
    float* out_mean_mag) {
    if (out_mean_mag) *out_mean_mag = 0.0f;
    if (!primary_luma || !secondary_luma || !in_band || !out_dx || !out_dy || width < 8 || height < 8) {
        return 0;
    }
    const int n = width * height;
    int bandCount = 0;
    for (int p = 0; p < n; ++p) if (in_band[p]) bandCount++;
    if (bandCount < 16) {
        std::fill(out_dx, out_dx + n, 0.0f);
        std::fill(out_dy, out_dy + n, 0.0f);
        return 0;
    }

    // 3-level Gaussian pyramid (Bouguet 2001, Pyramidal Iterative Lucas-Kanade)
    constexpr int kLevels = 3;
    int lw[kLevels] = {width, std::max(4, width / 2), std::max(4, width / 4)};
    int lh[kLevels] = {height, std::max(4, height / 2), std::max(4, height / 4)};
    std::vector<float> pri[kLevels], sec[kLevels];
    pri[0].resize(n);
    sec[0].resize(n);
    for (int p = 0; p < n; ++p) {
        pri[0][p] = static_cast<float>(primary_luma[p]);
        sec[0][p] = static_cast<float>(secondary_luma[p]);
    }
    for (int l = 0; l < kLevels - 1; ++l) {
        pri[l + 1] = downsampleSpherical(pri[l], lw[l], lh[l], lw[l + 1], lh[l + 1]);
        sec[l + 1] = downsampleSpherical(sec[l], lw[l], lh[l], lw[l + 1], lh[l + 1]);
    }

    std::vector<float> dx(n, 0.0f);
    std::vector<float> dy(n, 0.0f);

    for (int y = 0; y < height; ++y) {
        int row = y * width;
        for (int x = 0; x < width; ++x) {
            int p = row + x;
            if (!in_band[p]) continue;

            float vx = 0.0f, vy = 0.0f;
            for (int l = kLevels - 1; l >= 0; --l) {
                vx *= 2.0f;
                vy *= 2.0f;
                int cw = lw[l], ch = lh[l];
                float scaleX = static_cast<float>(cw) / static_cast<float>(width);
                float scaleY = static_cast<float>(ch) / static_cast<float>(height);
                int cx = std::clamp(static_cast<int>(x * scaleX), 0, cw - 1);
                int cy = std::clamp(static_cast<int>(y * scaleY), 2, ch - 3);

                // Compute 5x5 structure tensor on primary at level l.
                float gxx = 0.0f, gyy = 0.0f, gxy = 0.0f;
                float patchPri[25], patchIx[25], patchIy[25];
                int idx = 0;
                for (int wy = -2; wy <= 2; ++wy) {
                    int py = std::clamp(cy + wy, 1, ch - 2);
                    int pRow = py * cw;
                    int pUp = (py - 1) * cw;
                    int pDn = (py + 1) * cw;
                    for (int wx = -2; wx <= 2; ++wx) {
                        int px = (cx + wx) % cw;
                        if (px < 0) px += cw;
                        int pL = (px == 0) ? (cw - 1) : (px - 1);
                        int pR = (px == cw - 1) ? 0 : (px + 1);
                        float ix = 0.5f * (pri[l][pRow + pR] - pri[l][pRow + pL]);
                        float iy = 0.5f * (pri[l][pDn + px] - pri[l][pUp + px]);
                        patchPri[idx] = pri[l][pRow + px];
                        patchIx[idx] = ix;
                        patchIy[idx] = iy;
                        gxx += ix * ix;
                        gyy += iy * iy;
                        gxy += ix * iy;
                        idx++;
                    }
                }
                // Regularize slightly to avoid blow-up on aperture-problem edges.
                gxx += 4.0f;
                gyy += 4.0f;
                float det = gxx * gyy - gxy * gxy;
                if (det < 50.0f) continue;
                float invDet = 1.0f / det;

                // 4 Gauss-Newton iterations per level.
                float levelMax = max_flow_px * scaleX + 1.0f;
                for (int it = 0; it < 4; ++it) {
                    float bx = 0.0f, by = 0.0f;
                    int k = 0;
                    for (int wy = -2; wy <= 2; ++wy) {
                        float sy = static_cast<float>(cy + wy) + vy;
                        for (int wx = -2; wx <= 2; ++wx) {
                            float sx = static_cast<float>(cx + wx) + vx;
                            float secVal = sampleBilinearWrap(sec[l], cw, ch, sx, sy);
                            float diff = patchPri[k] - secVal;
                            bx += patchIx[k] * diff;
                            by += patchIy[k] * diff;
                            k++;
                        }
                    }
                    float ddx = (gyy * bx - gxy * by) * invDet;
                    float ddy = (-gxy * bx + gxx * by) * invDet;
                    vx = std::clamp(vx + ddx, -levelMax, levelMax);
                    vy = std::clamp(vy + ddy, -levelMax, levelMax);
                    if (ddx * ddx + ddy * ddy < 1e-3f) break;
                }
            }

            float magSq = vx * vx + vy * vy;
            float maxSq = max_flow_px * max_flow_px;
            if (magSq > maxSq) {
                float sc = max_flow_px / std::sqrt(magSq);
                vx *= sc;
                vy *= sc;
            }
            dx[p] = vx;
            dy[p] = vy;
        }
    }

    auto smoothDx = smoothFlowField(dx, width, height, 2);
    auto smoothDy = smoothFlowField(dy, width, height, 2);

    int32_t active = 0;
    double sumMag = 0.0;
    for (int p = 0; p < n; ++p) {
        if (!in_band[p]) {
            out_dx[p] = 0.0f;
            out_dy[p] = 0.0f;
        } else {
            out_dx[p] = smoothDx[p];
            out_dy[p] = smoothDy[p];
            float mag = std::sqrt(smoothDx[p] * smoothDx[p] + smoothDy[p] * smoothDy[p]);
            if (mag > 0.05f) {
                active++;
                sumMag += mag;
            }
        }
    }
    if (out_mean_mag && active > 0) {
        *out_mean_mag = static_cast<float>(sumMag / active);
    }
    return active;
}

void sphere_graph_cut_seams(
    int32_t num_frames,
    int32_t width,
    int32_t height,
    const uint32_t* pixels_argb,
    const uint8_t* valid,
    const float* score,
    const float* gradients,
    int32_t* labels,
    int32_t cycles) {
    if (num_frames < 2 || width <= 0 || height <= 0 || !pixels_argb || !valid || !score || !gradients || !labels) {
        return;
    }
    const int n = width * height;
    const float kInf = 1e6f;
    const float kSmoothScale = 3.5f;

    auto dataCost = [&](int frame, int p) -> float {
        size_t idx = static_cast<size_t>(frame) * n + p;
        if (!valid[idx]) return kInf;
        return 0.25f * (1.0f - std::clamp(score[idx], 0.0f, 1.0f));
    };

    auto smoothCost = [&](int la, int lb, int p, int q) -> float {
        if (la == lb) return 0.0f;
        if (la < 0 || lb < 0 || la >= num_frames || lb >= num_frames) return 0.0f;
        size_t iaP = static_cast<size_t>(la) * n + p;
        size_t ibP = static_cast<size_t>(lb) * n + p;
        size_t iaQ = static_cast<size_t>(la) * n + q;
        size_t ibQ = static_cast<size_t>(lb) * n + q;
        if (!valid[iaP] || !valid[ibP] || !valid[iaQ] || !valid[ibQ]) return 12.0f;
        float diffP = colorDistance(pixels_argb[iaP], pixels_argb[ibP]);
        float diffQ = colorDistance(pixels_argb[iaQ], pixels_argb[ibQ]);
        float grad = 0.25f * (gradients[iaP] + gradients[ibP] + gradients[iaQ] + gradients[ibQ]);
        return kSmoothScale * (0.5f * (diffP + diffQ) * (1.0f + 2.5f * grad) + 0.03f);
    };

    for (int cyc = 0; cyc < std::max(1, cycles); ++cyc) {
        bool changedAny = false;
        for (int alpha = 0; alpha < num_frames; ++alpha) {
            std::vector<int> activeIdx(n, -1);
            std::vector<int> activePixels;
            activePixels.reserve(n / 2);
            for (int p = 0; p < n; ++p) {
                if (valid[static_cast<size_t>(alpha) * n + p] && labels[p] >= 0) {
                    activeIdx[p] = static_cast<int>(activePixels.size());
                    activePixels.push_back(p);
                }
            }
            if (activePixels.empty()) continue;

            // Count auxiliary nodes needed for non-alpha pairs (lp != lq).
            int auxCount = 0;
            for (int p : activePixels) {
                int x = p % width;
                int y = p / width;
                int right = y * width + ((x == width - 1) ? 0 : (x + 1));
                if (activeIdx[right] >= 0 && labels[p] != labels[right] && labels[p] != alpha && labels[right] != alpha) {
                    auxCount++;
                }
                if (y + 1 < height) {
                    int down = (y + 1) * width + x;
                    if (activeIdx[down] >= 0 && labels[p] != labels[down] && labels[p] != alpha && labels[down] != alpha) {
                        auxCount++;
                    }
                }
            }

            int numActive = static_cast<int>(activePixels.size());
            int source = numActive + auxCount;
            int sink = source + 1;
            Dinic dinic(sink + 1);

            for (int u = 0; u < numActive; ++u) {
                int p = activePixels[u];
                int lp = labels[p];
                float dKeep = dataCost(lp, p);
                float dAlpha = dataCost(alpha, p);
                if (lp == alpha) {
                    // Under S = expand to alpha, T = keep lp: pinning u to S
                    // requires source -> u = INF (cutting it to put u in T costs INF).
                    dinic.addEdge(source, u, kInf);
                } else {
                    dinic.addEdge(source, u, dKeep);
                    dinic.addEdge(u, sink, dAlpha);
                }
            }

            int nextAux = numActive;
            auto addPairwise = [&](int u, int v, int p, int q) {
                int lp = labels[p];
                int lq = labels[q];
                if (lp == lq) {
                    if (lp != alpha) {
                        float w = smoothCost(lp, alpha, p, q);
                        dinic.addUndirectedEdge(u, v, w);
                    }
                } else if (lp == alpha) {
                    float w = smoothCost(alpha, lq, p, q);
                    dinic.addEdge(source, v, w);
                } else if (lq == alpha) {
                    float w = smoothCost(lp, alpha, p, q);
                    dinic.addEdge(source, u, w);
                } else {
                    // Triple-junction auxiliary node (Boykov, Veksler & Zabih, TPAMI 2001)
                    // Under S = alpha, T = keep: source -> aux = wPQ ensures:
                    //   (S,S) -> 0, (T,T) -> wPQ, (S,T) -> wQA, (T,S) -> wPA.
                    int aux = nextAux++;
                    float wPA = smoothCost(lp, alpha, p, q);
                    float wQA = smoothCost(lq, alpha, p, q);
                    float wPQ = smoothCost(lp, lq, p, q);
                    dinic.addUndirectedEdge(u, aux, wPA);
                    dinic.addUndirectedEdge(v, aux, wQA);
                    dinic.addEdge(source, aux, wPQ);
                }
            };

            auto addBoundary = [&](int u, int p, int q) {
                int lq = labels[q];
                if (lq < 0 || lq >= num_frames) return;
                int lp = labels[p];
                if (lp == alpha) return;
                float wAlpha = smoothCost(alpha, lq, p, q);
                float wKeep = smoothCost(lp, lq, p, q);
                dinic.addEdge(u, sink, wAlpha);
                dinic.addEdge(source, u, wKeep);
            };

            for (int u = 0; u < numActive; ++u) {
                int p = activePixels[u];
                int x = p % width;
                int y = p / width;
                int left = y * width + ((x == 0) ? (width - 1) : (x - 1));
                int right = y * width + ((x == width - 1) ? 0 : (x + 1));
                if (activeIdx[left] < 0) {
                    addBoundary(u, p, left);
                }
                int vR = activeIdx[right];
                if (vR >= 0 && vR != u) {
                    addPairwise(u, vR, p, right);
                } else if (vR < 0) {
                    addBoundary(u, p, right);
                }
                if (y > 0) {
                    int up = (y - 1) * width + x;
                    if (activeIdx[up] < 0) addBoundary(u, p, up);
                }
                if (y + 1 < height) {
                    int down = (y + 1) * width + x;
                    int vD = activeIdx[down];
                    if (vD >= 0) {
                        addPairwise(u, vD, p, down);
                    } else {
                        addBoundary(u, p, down);
                    }
                }
            }

            dinic.maxFlow(source, sink);
            for (int u = 0; u < numActive; ++u) {
                int p = activePixels[u];
                if (labels[p] != alpha && dinic.inSourceSet(u)) {
                    labels[p] = alpha;
                    changedAny = true;
                }
            }
        }
        if (!changedAny) break;
    }
}

int32_t sphere_estimate_vignette(
    int32_t num_samples,
    const double* log_ratio_corrected,
    const double* r2_first,
    const double* r2_second,
    double* out_c1,
    double* out_c2) {
    if (!out_c1 || !out_c2) return 0;
    *out_c1 = 0.0;
    *out_c2 = 0.0;
    if (num_samples < 64 || !log_ratio_corrected || !r2_first || !r2_second) return 0;

    double c1 = 0.0, c2 = 0.0;
    const double huberDelta = 0.08;
    const double reg = 2.5;

    for (int iter = 0; iter < 8; ++iter) {
        double a00 = reg, a01 = 0.0, a11 = reg * 2.0;
        double b0 = 0.0, b1 = 0.0;
        for (int i = 0; i < num_samples; ++i) {
            double d1 = r2_first[i] - r2_second[i];
            double d2 = r2_first[i] * r2_first[i] - r2_second[i] * r2_second[i];
            double pred = c1 * d1 + c2 * d2;
            double res = log_ratio_corrected[i] - pred;
            double absR = std::abs(res);
            double w = (absR <= huberDelta) ? 1.0 : (huberDelta / absR);
            a00 += w * d1 * d1;
            a01 += w * d1 * d2;
            a11 += w * d2 * d2;
            b0 += w * d1 * log_ratio_corrected[i];
            b1 += w * d2 * log_ratio_corrected[i];
        }
        double det = a00 * a11 - a01 * a01;
        if (std::abs(det) < 1e-12) return 0;
        c1 = std::clamp((a11 * b0 - a01 * b1) / det, -0.32, 0.04);
        c2 = std::clamp((-a01 * b0 + a00 * b1) / det, -0.22, 0.12);
    }

    if (std::abs(c1) < 1e-3 && std::abs(c2) < 1e-3) {
        *out_c1 = 0.0;
        *out_c2 = 0.0;
        return 0;
    }
    *out_c1 = c1;
    *out_c2 = c2;
    return 1;
}

SphereMultiBandHandle* sphere_mb_create(int32_t width, int32_t height, int32_t levels) {
    if (width <= 0 || height <= 0) return nullptr;
    auto* h = new SphereMultiBandHandle();
    h->width = width;
    h->height = height;
    h->levels = std::clamp(levels, 2, 7);
    int w = width, ht = height;
    for (int l = 0; l < h->levels; ++l) {
        h->levelW.push_back(w);
        h->levelH.push_back(ht);
        size_t sz = static_cast<size_t>(w) * ht;
        h->accR.emplace_back(sz, 0.0f);
        h->accG.emplace_back(sz, 0.0f);
        h->accB.emplace_back(sz, 0.0f);
        h->accW.emplace_back(sz, 0.0f);
        w = std::max(2, w / 2);
        ht = std::max(2, ht / 2);
    }
    return h;
}

void sphere_mb_feed(
    SphereMultiBandHandle* h,
    const float* lin_r,
    const float* lin_g,
    const float* lin_b,
    const uint8_t* valid,
    const float* seam_weight) {
    if (!h || !lin_r || !lin_g || !lin_b || !valid || !seam_weight) return;
    const size_t n0 = static_cast<size_t>(h->width) * h->height;

    std::vector<std::vector<float>> gR(h->levels), gG(h->levels), gB(h->levels), gV(h->levels), gW(h->levels);
    gR[0].resize(n0);
    gG[0].resize(n0);
    gB[0].resize(n0);
    gV[0].resize(n0);
    gW[0].resize(n0);
    for (size_t i = 0; i < n0; ++i) {
        float v = valid[i] ? 1.0f : 0.0f;
        gV[0][i] = v;
        gR[0][i] = lin_r[i] * v;
        gG[0][i] = lin_g[i] * v;
        gB[0][i] = lin_b[i] * v;
        gW[0][i] = valid[i] ? seam_weight[i] : 0.0f;
    }

    for (int l = 0; l < h->levels - 1; ++l) {
        int cw = h->levelW[l], ch = h->levelH[l];
        int nw = h->levelW[l + 1], nh = h->levelH[l + 1];
        gV[l + 1] = downsampleSpherical(gV[l], cw, ch, nw, nh);
        gR[l + 1] = downsampleSpherical(gR[l], cw, ch, nw, nh);
        gG[l + 1] = downsampleSpherical(gG[l], cw, ch, nw, nh);
        gB[l + 1] = downsampleSpherical(gB[l], cw, ch, nw, nh);
        gW[l + 1] = downsampleSpherical(gW[l], cw, ch, nw, nh);
    }

    // Exact Normalized Convolution (Knutsson & Westin, CVPR 1993):
    // keep gR/gG/gB pre-multiplied by gV at all levels and divide upsample(gPre)
    // by upsample(gV) to prevent zero-bleeding halos at frame boundaries.
    for (int l = 0; l < h->levels; ++l) {
        size_t sz = gV[l].size();
        if (l == h->levels - 1) {
            for (size_t i = 0; i < sz; ++i) {
                float vi = gV[l][i];
                if (vi <= 1e-4f) continue;
                float w = gW[l][i];
                float invV = 1.0f / vi;
                h->accR[l][i] += (gR[l][i] * invV) * w;
                h->accG[l][i] += (gG[l][i] * invV) * w;
                h->accB[l][i] += (gB[l][i] * invV) * w;
                h->accW[l][i] += w;
            }
        } else {
            int cw = h->levelW[l], ch = h->levelH[l];
            int nw = h->levelW[l + 1], nh = h->levelH[l + 1];
            auto upRPre = upsampleSpherical(gR[l + 1], nw, nh, cw, ch);
            auto upGPre = upsampleSpherical(gG[l + 1], nw, nh, cw, ch);
            auto upBPre = upsampleSpherical(gB[l + 1], nw, nh, cw, ch);
            auto upV = upsampleSpherical(gV[l + 1], nw, nh, cw, ch);
            for (size_t i = 0; i < sz; ++i) {
                float vi = gV[l][i];
                if (vi <= 1e-4f) continue;
                float w = gW[l][i];
                float invV = 1.0f / vi;
                float curR = gR[l][i] * invV;
                float curG = gG[l][i] * invV;
                float curB = gB[l][i] * invV;
                float baseR = (upV[i] > 1e-4f) ? (upRPre[i] / upV[i]) : curR;
                float baseG = (upV[i] > 1e-4f) ? (upGPre[i] / upV[i]) : curG;
                float baseB = (upV[i] > 1e-4f) ? (upBPre[i] / upV[i]) : curB;
                h->accR[l][i] += (curR - baseR) * w;
                h->accG[l][i] += (curG - baseG) * w;
                h->accB[l][i] += (curB - baseB) * w;
                h->accW[l][i] += w;
            }
        }
    }
}

void sphere_mb_blend(
    SphereMultiBandHandle* h,
    float* out_r,
    float* out_g,
    float* out_b) {
    if (!h || !out_r || !out_g || !out_b) return;
    int top = h->levels - 1;
    std::vector<float> curR(h->accR[top].size(), 0.0f);
    std::vector<float> curG(h->accG[top].size(), 0.0f);
    std::vector<float> curB(h->accB[top].size(), 0.0f);
    for (size_t i = 0; i < curR.size(); ++i) {
        float w = h->accW[top][i];
        if (w > 1e-5f) {
            curR[i] = h->accR[top][i] / w;
            curG[i] = h->accG[top][i] / w;
            curB[i] = h->accB[top][i] / w;
        }
    }
    for (int l = top - 1; l >= 0; --l) {
        int cw = h->levelW[l], ch = h->levelH[l];
        int pw = h->levelW[l + 1], ph = h->levelH[l + 1];
        auto upR = upsampleSpherical(curR, pw, ph, cw, ch);
        auto upG = upsampleSpherical(curG, pw, ph, cw, ch);
        auto upB = upsampleSpherical(curB, pw, ph, cw, ch);
        curR.resize(static_cast<size_t>(cw) * ch);
        curG.resize(static_cast<size_t>(cw) * ch);
        curB.resize(static_cast<size_t>(cw) * ch);
        for (size_t i = 0; i < curR.size(); ++i) {
            float w = h->accW[l][i];
            if (w > 1e-5f) {
                curR[i] = upR[i] + h->accR[l][i] / w;
                curG[i] = upG[i] + h->accG[l][i] / w;
                curB[i] = upB[i] + h->accB[l][i] / w;
            } else {
                curR[i] = upR[i];
                curG[i] = upG[i];
                curB[i] = upB[i];
            }
        }
    }
    for (size_t i = 0; i < curR.size(); ++i) {
        out_r[i] = std::clamp(curR[i], 0.0f, 1.0f);
        out_g[i] = std::clamp(curG[i], 0.0f, 1.0f);
        out_b[i] = std::clamp(curB[i], 0.0f, 1.0f);
    }
}

void sphere_mb_destroy(SphereMultiBandHandle* handle) {
    delete handle;
}

int32_t sphere_patch_nadir(
    uint32_t* pixels_argb,
    uint8_t* covered,
    int32_t width,
    int32_t height,
    double* out_patch_degrees) {
    if (out_patch_degrees) *out_patch_degrees = 0.0;
    if (!pixels_argb || !covered || width <= 0 || height <= 0) return 0;

    int startY = static_cast<int>(height * 0.72);
    int firstUncoveredY = height;
    int uncoveredCount = 0;
    for (int y = startY; y < height; ++y) {
        int row = y * width;
        for (int x = 0; x < width; ++x) {
            if (!covered[row + x]) {
                if (y < firstUncoveredY) firstUncoveredY = y;
                uncoveredCount++;
            }
        }
    }
    if (uncoveredCount == 0) return 0;

    double patchDeg = std::clamp(static_cast<double>(height - firstUncoveredY) / height * 180.0, 2.0, 40.0);
    if (out_patch_degrees) *out_patch_degrees = patchDeg;

    const auto& lut = srgbLut();
    const int diskSize = 192;
    const double halfDisk = diskSize * 0.5;
    const double maxTheta = std::min(kPi * 0.42, (patchDeg + 10.0) * kPi / 180.0);
    const double maxTan = std::tan(maxTheta);

    std::vector<float> rBuf(diskSize * diskSize, 0.0f);
    std::vector<float> gBuf(diskSize * diskSize, 0.0f);
    std::vector<float> bBuf(diskSize * diskSize, 0.0f);
    std::vector<uint8_t> known(diskSize * diskSize, 0);

    double sumR = 0.0, sumG = 0.0, sumB = 0.0;
    int knownCount = 0;
    for (int dy = 0; dy < diskSize; ++dy) {
        double ny = (dy + 0.5 - halfDisk) / halfDisk * maxTan;
        for (int dx = 0; dx < diskSize; ++dx) {
            double nx = (dx + 0.5 - halfDisk) / halfDisk * maxTan;
            double rho = std::hypot(nx, ny);
            double theta = std::atan(rho);
            double lat = -kPi * 0.5 + theta;
            double lon = std::atan2(ny, nx);
            double eqX = ((kPi - lon) / (2.0 * kPi)) * width - 0.5;
            double eqY = ((kPi * 0.5 - lat) / kPi) * height - 0.5;
            int ix = static_cast<int>(std::floor(eqX)) % width;
            if (ix < 0) ix += width;
            int iy = std::clamp(static_cast<int>(std::floor(eqY)), 0, height - 1);
            int p = iy * width + ix;
            int dp = dy * diskSize + dx;
            if (covered[p]) {
                uint32_t c = pixels_argb[p];
                float lr = lut[(c >> 16) & 0xff];
                float lg = lut[(c >> 8) & 0xff];
                float lb = lut[c & 0xff];
                rBuf[dp] = lr;
                gBuf[dp] = lg;
                bBuf[dp] = lb;
                known[dp] = 1;
                sumR += lr; sumG += lg; sumB += lb;
                knownCount++;
            }
        }
    }
    if (knownCount == 0) return 0;

    float meanR = static_cast<float>(sumR / knownCount);
    float meanG = static_cast<float>(sumG / knownCount);
    float meanB = static_cast<float>(sumB / knownCount);
    for (int i = 0; i < diskSize * diskSize; ++i) {
        if (!known[i]) {
            rBuf[i] = meanR;
            gBuf[i] = meanG;
            bBuf[i] = meanB;
        }
    }

    // Harmonic diffusion (SOR) on tangent disk.
    const float omega = 1.65f;
    for (int iter = 0; iter < 60; ++iter) {
        for (int dy = 1; dy < diskSize - 1; ++dy) {
            int row = dy * diskSize;
            for (int dx = 1; dx < diskSize - 1; ++dx) {
                int i = row + dx;
                if (known[i]) continue;
                float avgR = 0.25f * (rBuf[i - 1] + rBuf[i + 1] + rBuf[i - diskSize] + rBuf[i + diskSize]);
                float avgG = 0.25f * (gBuf[i - 1] + gBuf[i + 1] + gBuf[i - diskSize] + gBuf[i + diskSize]);
                float avgB = 0.25f * (bBuf[i - 1] + bBuf[i + 1] + bBuf[i - diskSize] + bBuf[i + diskSize]);
                rBuf[i] += omega * (avgR - rBuf[i]);
                gBuf[i] += omega * (avgG - gBuf[i]);
                bBuf[i] += omega * (avgB - bBuf[i]);
            }
        }
    }

    int patched = 0;
    for (int y = startY; y < height; ++y) {
        double lat = kPi * 0.5 - kPi * (y + 0.5) / height;
        double theta = lat + kPi * 0.5;
        if (theta >= maxTheta) continue;
        double rho = std::tan(theta);
        int row = y * width;
        for (int x = 0; x < width; ++x) {
            int p = row + x;
            if (covered[p]) continue;
            double lon = kPi - 2.0 * kPi * (x + 0.5) / width;
            double fx = (rho * std::cos(lon) / maxTan) * halfDisk + halfDisk - 0.5;
            double fy = (rho * std::sin(lon) / maxTan) * halfDisk + halfDisk - 0.5;
            int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, diskSize - 2);
            int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, diskSize - 2);
            float tx = static_cast<float>(std::clamp(fx - x0, 0.0, 1.0));
            float ty = static_cast<float>(std::clamp(fy - y0, 0.0, 1.0));
            int p00 = y0 * diskSize + x0;
            int p10 = p00 + 1;
            int p01 = p00 + diskSize;
            int p11 = p01 + 1;
            float w00 = (1.0f - tx) * (1.0f - ty);
            float w10 = tx * (1.0f - ty);
            float w01 = (1.0f - tx) * ty;
            float w11 = tx * ty;
            float lr = rBuf[p00] * w00 + rBuf[p10] * w10 + rBuf[p01] * w01 + rBuf[p11] * w11;
            float lg = gBuf[p00] * w00 + gBuf[p10] * w10 + gBuf[p01] * w01 + gBuf[p11] * w11;
            float lb = bBuf[p00] * w00 + bBuf[p10] * w10 + bBuf[p01] * w01 + bBuf[p11] * w11;
            pixels_argb[p] = 0xff000000u
                | (static_cast<uint32_t>(linearToSrgbByte(lr)) << 16)
                | (static_cast<uint32_t>(linearToSrgbByte(lg)) << 8)
                | static_cast<uint32_t>(linearToSrgbByte(lb));
            covered[p] = 1;
            patched++;
        }
    }
    return patched;
}

int32_t sphere_fill_micro_holes(
    uint32_t* pixels_argb,
    uint8_t* covered,
    int32_t width,
    int32_t height) {
    if (!pixels_argb || !covered || width <= 0 || height <= 0) return 0;
    const auto& lut = srgbLut();
    const int limitY = static_cast<int>(height * 0.85);
    int totalFilled = 0;
    std::vector<int> toFill;
    std::vector<uint32_t> fillColors;

    for (int pass = 0; pass < 32; ++pass) {
        toFill.clear();
        fillColors.clear();
        for (int y = 0; y < limitY; ++y) {
            int row = y * width;
            int upRow = std::max(0, y - 1) * width;
            int dnRow = std::min(height - 1, y + 1) * width;
            for (int x = 0; x < width; ++x) {
                int p = row + x;
                if (covered[p]) continue;
                int xl = (x == 0) ? (width - 1) : (x - 1);
                int xr = (x == width - 1) ? 0 : (x + 1);
                int neigh[4] = {row + xl, row + xr, upRow + x, dnRow + x};
                float sr = 0.0f, sg = 0.0f, sb = 0.0f;
                int cnt = 0;
                for (int nIdx : neigh) {
                    if (covered[nIdx]) {
                        uint32_t c = pixels_argb[nIdx];
                        sr += lut[(c >> 16) & 0xff];
                        sg += lut[(c >> 8) & 0xff];
                        sb += lut[c & 0xff];
                        cnt++;
                    }
                }
                if (cnt >= 2) {
                    uint32_t avg = 0xff000000u
                        | (static_cast<uint32_t>(linearToSrgbByte(sr / cnt)) << 16)
                        | (static_cast<uint32_t>(linearToSrgbByte(sg / cnt)) << 8)
                        | static_cast<uint32_t>(linearToSrgbByte(sb / cnt));
                    toFill.push_back(p);
                    fillColors.push_back(avg);
                }
            }
        }
        if (toFill.empty()) break;
        for (size_t i = 0; i < toFill.size(); ++i) {
            pixels_argb[toFill[i]] = fillColors[i];
            covered[toFill[i]] = 1;
        }
        totalFilled += static_cast<int>(toFill.size());
    }
    return totalFilled;
}

int32_t sphere_ransac_2pt_rotation(
    int32_t num_pairs,
    const double* from_xyz,
    const double* to_xyz,
    double threshold_deg,
    int32_t min_inliers,
    int32_t seed,
    double* out_quat_wxyz,
    uint8_t* out_inlier_mask) {
    if (num_pairs < 2 || !from_xyz || !to_xyz || !out_quat_wxyz) return 0;

    std::vector<Vec3> from(num_pairs), to(num_pairs);
    for (int i = 0; i < num_pairs; ++i) {
        from[i] = Vec3{from_xyz[i * 3], from_xyz[i * 3 + 1], from_xyz[i * 3 + 2]}.normalized();
        to[i] = Vec3{to_xyz[i * 3], to_xyz[i * 3 + 1], to_xyz[i * 3 + 2]}.normalized();
    }

    double threshRad = threshold_deg * kPi / 180.0;
    double cosThresh = std::cos(threshRad);
    uint64_t rng = static_cast<uint64_t>(seed) * 6364136223846793005ULL + 1442695040888963407ULL;
    auto nextInt = [&](int bound) -> int {
        rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<int>((rng >> 33) % static_cast<uint64_t>(bound));
    };

    std::vector<int> bestInliers;
    for (int iter = 0; iter < 240; ++iter) {
        int i0 = nextInt(num_pairs);
        int i1 = nextInt(num_pairs - 1);
        if (i1 >= i0) i1++;
        double dotA = std::clamp(from[i0].dot(from[i1]), -1.0, 1.0);
        double dotB = std::clamp(to[i0].dot(to[i1]), -1.0, 1.0);
        if (std::abs(dotA) > 0.995 || std::abs(dotB) > 0.995) continue;
        if (std::abs(std::acos(dotA) - std::acos(dotB)) > 2.0 * threshRad) continue;
        Quat cand;
        if (!triadRotation(from[i0], from[i1], to[i0], to[i1], cand)) continue;
        std::vector<int> inliers;
        for (int k = 0; k < num_pairs; ++k) {
            if (cand.rotate(from[k]).dot(to[k]) >= cosThresh) {
                inliers.push_back(k);
            }
        }
        if (inliers.size() > bestInliers.size()) {
            bestInliers = std::move(inliers);
        }
    }

    if (static_cast<int>(bestInliers.size()) < min_inliers) return 0;
    Quat refined = wahbaJacobi(from, to, bestInliers);
    out_quat_wxyz[0] = refined.w;
    out_quat_wxyz[1] = refined.x;
    out_quat_wxyz[2] = refined.y;
    out_quat_wxyz[3] = refined.z;
    if (out_inlier_mask) {
        std::fill(out_inlier_mask, out_inlier_mask + num_pairs, 0);
        for (int idx : bestInliers) out_inlier_mask[idx] = 1;
    }
    return static_cast<int32_t>(bestInliers.size());
}

void sphere_bundle_adjust_joint(
    int32_t num_frames,
    const double* original_quats_wxyz,
    const double* initial_quats_wxyz,
    int32_t num_obs,
    const int32_t* obs_from,
    const int32_t* obs_to,
    const double* obs_a_xyz,
    const double* obs_b_xyz,
    int32_t optimize_focal,
    int32_t apply_leveling,
    double* out_quats_wxyz,
    double* out_focal_scale) {
    if (out_focal_scale) *out_focal_scale = 1.0;
    if (num_frames <= 0 || !original_quats_wxyz || !initial_quats_wxyz || !out_quats_wxyz) return;

    std::vector<Quat> original(num_frames), current(num_frames);
    for (int i = 0; i < num_frames; ++i) {
        original[i] = Quat{
            original_quats_wxyz[i * 4], original_quats_wxyz[i * 4 + 1],
            original_quats_wxyz[i * 4 + 2], original_quats_wxyz[i * 4 + 3]
        }.normalized();
        current[i] = Quat{
            initial_quats_wxyz[i * 4], initial_quats_wxyz[i * 4 + 1],
            initial_quats_wxyz[i * 4 + 2], initial_quats_wxyz[i * 4 + 3]
        }.normalized();
    }

    auto writeOut = [&](double fScale) {
        for (int i = 0; i < num_frames; ++i) {
            out_quats_wxyz[i * 4] = current[i].w;
            out_quats_wxyz[i * 4 + 1] = current[i].x;
            out_quats_wxyz[i * 4 + 2] = current[i].y;
            out_quats_wxyz[i * 4 + 3] = current[i].z;
        }
        if (out_focal_scale) *out_focal_scale = fScale;
    };

    if (num_frames < 2 || num_obs <= 0 || !obs_from || !obs_to || !obs_a_xyz || !obs_b_xyz) {
        writeOut(1.0);
        return;
    }

    struct Obs {
        int from;
        int to;
        Vec3 a;
        Vec3 b;
        double weight;
        bool isVisual;
    };

    std::vector<int> parent(num_frames);
    for (int i = 0; i < num_frames; ++i) parent[i] = i;
    auto findRoot = [&](int x) {
        int r = x;
        while (parent[r] != r) { parent[r] = parent[parent[r]]; r = parent[r]; }
        return r;
    };

    std::vector<int> degree(num_frames, 0);
    std::vector<Obs> allObs;
    allObs.reserve(static_cast<size_t>(num_obs) + num_frames * 2);
    for (int k = 0; k < num_obs; ++k) {
        int fi = obs_from[k], ti = obs_to[k];
        if (fi < 0 || fi >= num_frames || ti < 0 || ti >= num_frames || fi == ti) continue;
        allObs.push_back({
            fi, ti,
            Vec3{obs_a_xyz[k * 3], obs_a_xyz[k * 3 + 1], obs_a_xyz[k * 3 + 2]}.normalized(),
            Vec3{obs_b_xyz[k * 3], obs_b_xyz[k * 3 + 1], obs_b_xyz[k * 3 + 2]}.normalized(),
            1.0, true
        });
        degree[fi]++; degree[ti]++;
        int ra = findRoot(fi), rb = findRoot(ti);
        if (ra != rb) {
            if (ra < rb) parent[rb] = ra; else parent[ra] = rb;
        }
    }

    const Vec3 imuBasis[2] = {{0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}};
    for (int i = 1; i < num_frames; ++i) {
        int ra = findRoot(i - 1), rb = findRoot(i);
        if (ra != rb) {
            Quat rel = original[i].conjugate().multiply(original[i - 1]);
            for (const Vec3& a : imuBasis) {
                allObs.push_back({i - 1, i, a, rel.rotate(a), 0.08, false});
            }
            degree[i - 1]++; degree[i]++;
            if (ra < rb) parent[rb] = ra; else parent[ra] = rb;
        }
    }

    std::vector<uint8_t> anchors(num_frames, 0);
    for (int i = 0; i < num_frames; ++i) anchors[findRoot(i)] = 1;

    std::vector<int> varIdx(num_frames, -1);
    int numFree = 0;
    for (int i = 0; i < num_frames; ++i) {
        if (!anchors[i] && degree[i] > 0) varIdx[i] = numFree++;
    }
    if (numFree == 0) {
        writeOut(1.0);
        return;
    }

    const int focalIdx = optimize_focal ? (numFree * 3) : -1;
    const int dim = numFree * 3 + (optimize_focal ? 1 : 0);
    const double huberDelta = 0.015;
    const double gravityPriorWeight = 0.25;
    const double yawPriorWeight = 0.02;
    const double focalPriorWeight = 2.0;

    auto huberCost = [&](double e) {
        return (e <= huberDelta) ? (0.5 * e * e) : (huberDelta * (e - 0.5 * huberDelta));
    };

    auto totalCost = [&](const std::vector<Quat>& poses, double logFocal) {
        double fScale = std::exp(logFocal);
        double cost = 0.0;
        for (const auto& obs : allObs) {
            Vec3 a = obs.isVisual ? scaleBearing(obs.a, fScale) : obs.a;
            Vec3 b = obs.isVisual ? scaleBearing(obs.b, fScale) : obs.b;
            Vec3 u = poses[obs.from].rotate(a);
            Vec3 v = poses[obs.to].rotate(b);
            double rx = u.x - v.x, ry = u.y - v.y, rz = u.z - v.z;
            cost += obs.weight * huberCost(std::sqrt(rx * rx + ry * ry + rz * rz));
        }
        for (int i = 0; i < num_frames; ++i) {
            if (varIdx[i] < 0) continue;
            Vec3 p = logRotation(poses[i].multiply(original[i].conjugate()));
            cost += 0.5 * (gravityPriorWeight * (p.x * p.x + p.y * p.y) + yawPriorWeight * p.z * p.z);
        }
        if (focalIdx >= 0) {
            cost += 0.5 * focalPriorWeight * logFocal * logFocal;
        }
        return cost;
    };

    double currentLogFocal = 0.0;
    double currentCost = totalCost(current, currentLogFocal);
    double lambda = 1e-3;
    std::vector<double> hMat(static_cast<size_t>(dim) * dim, 0.0);
    std::vector<double> gVec(dim, 0.0);
    std::vector<double> damped(static_cast<size_t>(dim) * dim, 0.0);
    std::vector<double> step(dim, 0.0);

    auto H = [&](int r, int c) -> double& { return hMat[static_cast<size_t>(r) * dim + c]; };
    auto addJtJ = [&](int br, int bc, const Vec3& a, const Vec3& b, double w) {
        double dot = a.dot(b);
        H(br, bc) += w * (dot - b.x * a.x);
        H(br, bc + 1) += w * (-b.x * a.y);
        H(br, bc + 2) += w * (-b.x * a.z);
        H(br + 1, bc) += w * (-b.y * a.x);
        H(br + 1, bc + 1) += w * (dot - b.y * a.y);
        H(br + 1, bc + 2) += w * (-b.y * a.z);
        H(br + 2, bc) += w * (-b.z * a.x);
        H(br + 2, bc + 1) += w * (-b.z * a.y);
        H(br + 2, bc + 2) += w * (dot - b.z * a.z);
    };

    for (int iter = 0; iter < 24; ++iter) {
        std::fill(hMat.begin(), hMat.end(), 0.0);
        std::fill(gVec.begin(), gVec.end(), 0.0);
        double fScale = std::exp(currentLogFocal);

        for (const auto& obs : allObs) {
            int vi = varIdx[obs.from];
            int vj = varIdx[obs.to];
            bool useFocal = (focalIdx >= 0 && obs.isVisual);
            if (vi < 0 && vj < 0 && !useFocal) continue;

            Vec3 a = useFocal ? scaleBearing(obs.a, fScale) : obs.a;
            Vec3 b = useFocal ? scaleBearing(obs.b, fScale) : obs.b;
            Vec3 u = current[obs.from].rotate(a);
            Vec3 v = current[obs.to].rotate(b);
            double rx = u.x - v.x, ry = u.y - v.y, rz = u.z - v.z;
            double err = std::sqrt(rx * rx + ry * ry + rz * rz);
            double w = obs.weight * ((err <= huberDelta) ? 1.0 : (huberDelta / err));

            if (vi >= 0) {
                int bi = vi * 3;
                addJtJ(bi, bi, u, u, w);
                gVec[bi] += w * (ry * u.z - rz * u.y);
                gVec[bi + 1] += w * (rz * u.x - rx * u.z);
                gVec[bi + 2] += w * (rx * u.y - ry * u.x);
            }
            if (vj >= 0) {
                int bj = vj * 3;
                addJtJ(bj, bj, v, v, w);
                gVec[bj] += w * (v.y * rz - v.z * ry);
                gVec[bj + 1] += w * (v.z * rx - v.x * rz);
                gVec[bj + 2] += w * (v.x * ry - v.y * rx);
            }
            if (vi >= 0 && vj >= 0) {
                int bi = vi * 3, bj = vj * 3;
                addJtJ(bi, bj, u, v, -w);
                addJtJ(bj, bi, v, u, -w);
            }
            if (useFocal) {
                Vec3 du = current[obs.from].rotate(dBearingDLogFocal(a));
                Vec3 dv = current[obs.to].rotate(dBearingDLogFocal(b));
                Vec3 jf{du.x - dv.x, du.y - dv.y, du.z - dv.z};
                H(focalIdx, focalIdx) += w * jf.dot(jf);
                gVec[focalIdx] -= w * (jf.x * rx + jf.y * ry + jf.z * rz);
                if (vi >= 0) {
                    int bi = vi * 3;
                    Vec3 his = u.cross(jf);
                    H(bi, focalIdx) += w * his.x; H(focalIdx, bi) += w * his.x;
                    H(bi + 1, focalIdx) += w * his.y; H(focalIdx, bi + 1) += w * his.y;
                    H(bi + 2, focalIdx) += w * his.z; H(focalIdx, bi + 2) += w * his.z;
                }
                if (vj >= 0) {
                    int bj = vj * 3;
                    Vec3 hjs = jf.cross(v);
                    H(bj, focalIdx) += w * hjs.x; H(focalIdx, bj) += w * hjs.x;
                    H(bj + 1, focalIdx) += w * hjs.y; H(focalIdx, bj + 1) += w * hjs.y;
                    H(bj + 2, focalIdx) += w * hjs.z; H(focalIdx, bj + 2) += w * hjs.z;
                }
            }
        }

        for (int i = 0; i < num_frames; ++i) {
            int vi = varIdx[i];
            if (vi < 0) continue;
            int b = vi * 3;
            Vec3 p = logRotation(current[i].multiply(original[i].conjugate()));
            H(b, b) += gravityPriorWeight;
            H(b + 1, b + 1) += gravityPriorWeight;
            H(b + 2, b + 2) += yawPriorWeight;
            gVec[b] -= gravityPriorWeight * p.x;
            gVec[b + 1] -= gravityPriorWeight * p.y;
            gVec[b + 2] -= yawPriorWeight * p.z;
        }
        if (focalIdx >= 0) {
            H(focalIdx, focalIdx) += focalPriorWeight;
            gVec[focalIdx] -= focalPriorWeight * currentLogFocal;
        }

        bool accepted = false;
        double maxStep = 0.0;
        for (int trial = 0; trial < 6; ++trial) {
            for (int r = 0; r < dim; ++r) {
                for (int c = 0; c < dim; ++c) {
                    double val = hMat[static_cast<size_t>(r) * dim + c];
                    damped[static_cast<size_t>(r) * dim + c] = (r == c) ? (val * (1.0 + lambda) + 1e-6) : val;
                }
            }
            if (!solveCholesky(damped, gVec, dim, step)) {
                lambda = std::min(lambda * 10.0, 1e6);
                continue;
            }
            maxStep = 0.0;
            for (double v : step) maxStep = std::max(maxStep, std::abs(v));
            std::vector<Quat> cand = current;
            for (int i = 0; i < num_frames; ++i) {
                int vi = varIdx[i];
                if (vi < 0) continue;
                int b = vi * 3;
                cand[i] = expRotation(step[b], step[b + 1], step[b + 2]).multiply(current[i]);
            }
            double candLogFocal = (focalIdx >= 0) ? std::clamp(currentLogFocal + step[focalIdx], -0.15, 0.15) : 0.0;
            double candCost = totalCost(cand, candLogFocal);
            if (candCost < currentCost) {
                current = std::move(cand);
                currentLogFocal = candLogFocal;
                currentCost = candCost;
                lambda = std::max(lambda / 3.0, 1e-7);
                accepted = true;
                break;
            } else {
                lambda = std::min(lambda * 5.0, 1e6);
            }
        }
        if (!accepted || maxStep < 1e-6) break;
    }

    // Global Horizon Leveling (Automatic Straightening, Brown & Lowe 2007, Sec. 5)
    if (apply_leveling) {
        const Vec3 up{0.0, 0.0, 1.0};
        double sx = 0.0, sy = 0.0, sz = 0.0;
        for (int i = 0; i < num_frames; ++i) {
            Vec3 gWorld = current[i].rotate(original[i].conjugate().rotate(up));
            sx += gWorld.x; sy += gWorld.y; sz += gWorld.z;
        }
        double norm = std::sqrt(sx * sx + sy * sy + sz * sz);
        if (norm > 1e-6) {
            Vec3 gMean{sx / norm, sy / norm, sz / norm};
            Vec3 axis = gMean.cross(up);
            double sinA = axis.norm();
            double cosA = std::clamp(gMean.dot(up), -1.0, 1.0);
            double tiltRad = std::atan2(sinA, cosA);
            if (tiltRad > 1e-6 && tiltRad <= 12.0 * kPi / 180.0 && sinA > 1e-9) {
                Quat qLevel = expRotation(axis.x / sinA * tiltRad, axis.y / sinA * tiltRad, axis.z / sinA * tiltRad);
                for (int i = 0; i < num_frames; ++i) {
                    current[i] = qLevel.multiply(current[i]).normalized();
                }
            }
        }
    }

    writeOut(std::exp(currentLogFocal));
}

}  // extern "C"

namespace sphere {

std::vector<float> smoothSpherical(const std::vector<float>& field, int width, int height) {
    const int halfW = std::max(2, width / 2);
    const int halfH = std::max(2, height / 2);
    return upsampleSpherical(
        downsampleSpherical(field, width, height, halfW, halfH), halfW, halfH, width, height);
}

}  // namespace sphere
