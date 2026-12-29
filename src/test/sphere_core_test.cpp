#include "sphere_core.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <random>
#include <vector>

static constexpr double kPi = 3.14159265358979323846;

struct Quat {
    double w, x, y, z;
    Quat norm() const {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        return {w / n, x / n, y / n, z / n};
    }
    Quat conj() const { return {w, -x, -y, -z}; }
    void rotate(double vx, double vy, double vz, double& ox, double& oy, double& oz) const {
        double tx = 2.0 * (y * vz - z * vy);
        double ty = 2.0 * (z * vx - x * vz);
        double tz = 2.0 * (x * vy - y * vx);
        ox = vx + w * tx + y * tz - z * ty;
        oy = vy + w * ty + z * tx - x * tz;
        oz = vz + w * tz + x * ty - y * tx;
    }
};

static Quat axisAngle(double ax, double ay, double az, double deg) {
    double n = std::sqrt(ax * ax + ay * ay + az * az);
    double half = deg * kPi / 360.0;
    double s = std::sin(half) / n;
    return Quat{std::cos(half), ax * s, ay * s, az * s}.norm();
}

static void testVignette() {
    std::vector<double> ratios, r2a, r2b;
    const double trueC1 = -0.30, trueC2 = 0.08;
    for (int i = 0; i < 400; ++i) {
        double a = static_cast<double>(i % 20) / 20.0;
        double b = static_cast<double>((i * 7) % 20) / 20.0;
        if (std::abs(a - b) < 0.1) continue;
        double va = 1.0 + trueC1 * a + trueC2 * a * a;
        double vb = 1.0 + trueC1 * b + trueC2 * b * b;
        double lr = std::log(va / vb);
        if (i % 15 == 0) lr += 0.9; // outlier
        ratios.push_back(lr);
        r2a.push_back(a);
        r2b.push_back(b);
    }
    double c1 = 0.0, c2 = 0.0;
    int ok = sphere_estimate_vignette(static_cast<int32_t>(ratios.size()), ratios.data(), r2a.data(), r2b.data(), &c1, &c2);
    assert(ok == 1);
    double vEdgeTrue = 1.0 + trueC1 + trueC2;
    double vEdgeEst = 1.0 + c1 + c2;
    assert(c1 < -0.10);
    assert(std::abs(vEdgeEst - vEdgeTrue) < 0.05);
    std::cout << "[PASS] testVignette (c1=" << c1 << ", c2=" << c2 << ", vEdge=" << vEdgeEst << " vs " << vEdgeTrue << ")\n";
}

static void testGraphCut() {
    const int w = 24, h = 12, n = w * h;
    std::vector<uint32_t> pixels(2 * n, 0xff808080u);
    std::vector<uint8_t> valid(2 * n, 1);
    std::vector<float> score(2 * n, 0.5f);
    std::vector<float> grad(2 * n, 0.0f);
    std::vector<int32_t> labels(n, 0);

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int p = y * w + x;
            score[0 * n + p] = (x < w / 2) ? 0.9f : 0.2f;
            score[1 * n + p] = (x >= w / 2) ? 0.9f : 0.2f;
            labels[p] = (x < w / 2) ? 0 : 1;
            // High-contrast parallax object at center (x in 10..13)
            if (x >= 10 && x <= 13 && y >= 3 && y <= 8) {
                pixels[0 * n + p] = 0xffffffffu;
                pixels[1 * n + p] = 0xff000000u;
                grad[0 * n + p] = 0.9f;
                grad[1 * n + p] = 0.9f;
            }
        }
    }
    sphere_graph_cut_seams(2, w, h, pixels.data(), valid.data(), score.data(), grad.data(), labels.data(), 2);
    // All pixels of the parallax object should share the same label (no cut through the object).
    int objLabel = labels[5 * w + 11];
    for (int y = 4; y <= 7; ++y) {
        for (int x = 10; x <= 13; ++x) {
            assert(labels[y * w + x] == objLabel);
        }
    }
    std::cout << "[PASS] testGraphCut (object kept whole under label " << objLabel << ")\n";
}

static void testMultiBandAndNadir() {
    const int w = 64, h = 32, n = w * h;
    auto* mb = sphere_mb_create(w, h, 5);
    assert(mb != nullptr);
    std::vector<float> r0(n, 0.8f), g0(n, 0.8f), b0(n, 0.8f), w0(n, 0.0f);
    std::vector<float> r1(n, 0.4f), g1(n, 0.4f), b1(n, 0.4f), w1(n, 0.0f);
    std::vector<uint8_t> valid(n, 1);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            if (x < w / 2) w0[y * w + x] = 1.0f; else w1[y * w + x] = 1.0f;
        }
    }
    sphere_mb_feed(mb, r0.data(), g0.data(), b0.data(), valid.data(), w0.data());
    sphere_mb_feed(mb, r1.data(), g1.data(), b1.data(), valid.data(), w1.data());
    std::vector<float> outR(n), outG(n), outB(n);
    sphere_mb_blend(mb, outR.data(), outG.data(), outB.data());
    sphere_mb_destroy(mb);

    // Smooth step across x = w/2 (much smaller than raw 0.4 jump).
    float jump = std::abs(outR[16 * w + w / 2] - outR[16 * w + w / 2 - 1]);
    assert(jump < 0.25f);
    std::cout << "[PASS] testMultiBand (seam jump=" << jump << ")\n";

    // Nadir patch test
    std::vector<uint32_t> img(n, 0xff4080c0u);
    std::vector<uint8_t> cov(n, 1);
    for (int y = h - 4; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            img[y * w + x] = 0xff000000u;
            cov[y * w + x] = 0;
        }
    }
    double patchDeg = 0.0;
    int patched = sphere_patch_nadir(img.data(), cov.data(), w, h, &patchDeg);
    assert(patched == 4 * w);
    assert(patchDeg > 10.0);
    // Upper hemisphere untouched
    assert(img[0] == 0xff4080c0u);
    std::cout << "[PASS] testNadirPatch (patched=" << patched << ", deg=" << patchDeg << ")\n";
}

static void testRansacAndJointBA() {
    Quat truth = axisAngle(0.3, -0.5, 0.8, 42.0);
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> dist(-0.55, 0.55);
    std::vector<double> from, to;
    for (int i = 0; i < 30; ++i) {
        double x = dist(rng), y = dist(rng), z = -1.0;
        double ln = std::sqrt(x * x + y * y + z * z);
        x /= ln; y /= ln; z /= ln;
        double bx, by, bz;
        truth.rotate(x, y, z, bx, by, bz);
        from.insert(from.end(), {x, y, z});
        to.insert(to.end(), {bx, by, bz});
    }
    for (int i = 0; i < 12; ++i) {
        from.insert(from.end(), {dist(rng), dist(rng), -1.0});
        to.insert(to.end(), {dist(rng), dist(rng), -1.0});
    }
    double outQ[4] = {};
    int inliers = sphere_ransac_2pt_rotation(42, from.data(), to.data(), 2.0, 12, 17, outQ, nullptr);
    assert(inliers >= 28);
    double dot = std::abs(outQ[0] * truth.w + outQ[1] * truth.x + outQ[2] * truth.y + outQ[3] * truth.z);
    double errDeg = 2.0 * std::acos(std::min(1.0, dot)) * 180.0 / kPi;
    assert(errDeg < 0.5);
    std::cout << "[PASS] testRansac2Pt (inliers=" << inliers << ", errDeg=" << errDeg << ")\n";

    // Joint BA recovering 6% focal scale error in 6-camera 360° loop
    const int n = 6;
    const double trueScale = 1.06;
    std::vector<Quat> poses(n);
    std::vector<double> origQ(n * 4);
    for (int i = 0; i < n; ++i) {
        poses[i] = axisAngle(0.0, 1.0, 0.0, i * 60.0);
        origQ[i * 4] = poses[i].w;
        origQ[i * 4 + 1] = poses[i].x;
        origQ[i * 4 + 2] = poses[i].y;
        origQ[i * 4 + 3] = poses[i].z;
    }
    std::vector<int32_t> oFrom, oTo;
    std::vector<double> oA, oB;
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        double midYaw = (i + 0.5) * (60.0 * kPi / 180.0);
        for (double elevDeg : {-14.0, -7.0, 0.0, 7.0, 14.0}) {
            for (double yawOff : {-6.0, 0.0, 6.0}) {
                double yaw = midYaw + yawOff * kPi / 180.0;
                double elev = elevDeg * kPi / 180.0;
                double wx = -std::cos(elev) * std::sin(yaw);
                double wy = std::sin(elev);
                double wz = -std::cos(elev) * std::cos(yaw);
                double ax, ay, az, bx, by, bz;
                poses[i].conj().rotate(wx, wy, wz, ax, ay, az);
                poses[j].conj().rotate(wx, wy, wz, bx, by, bz);
                if (-az <= 0.2 || -bz <= 0.2) continue;
                oFrom.push_back(i);
                oTo.push_back(j);
                oA.insert(oA.end(), {ax * trueScale, ay * trueScale, az});
                oB.insert(oB.end(), {bx * trueScale, by * trueScale, bz});
            }
        }
    }
    std::vector<double> outBA(n * 4);
    double estScale = 1.0;
    sphere_bundle_adjust_joint(
        n, origQ.data(), origQ.data(),
        static_cast<int32_t>(oFrom.size()), oFrom.data(), oTo.data(), oA.data(), oB.data(),
        1, 0, outBA.data(), &estScale);
    assert(std::abs(estScale - trueScale) < 0.015);
    std::cout << "[PASS] testJointBA (focalScale=" << estScale << " vs " << trueScale << ")\n";
}

static void testGraphCutTripleJunctionAndBorderHalo() {
    // 3-label triple junction: frames 0 and 1 disagree strongly on a central seam,
    // while frame 2 agrees smoothly with both and should expand cleanly to resolve
    // the triple junction (exercises auxiliary node `source -> aux` polarity).
    const int w = 24, h = 12, n = w * h;
    std::vector<uint32_t> pixels(3 * n, 0xff808080u);
    std::vector<uint8_t> valid(3 * n, 1);
    std::vector<float> score(3 * n, 0.5f);
    std::vector<float> grad(3 * n, 0.0f);
    std::vector<int32_t> labels(n, 0);

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int p = y * w + x;
            labels[p] = (x < w / 2) ? 0 : 1;
            // Frame 0 and 1 have strong disagreement across x = w/2
            pixels[0 * n + p] = 0xffffffffu;
            pixels[1 * n + p] = 0xff000000u;
            // Frame 2 matches frame 0 on left, frame 1 on right, with high score in middle
            pixels[2 * n + p] = (x < w / 2) ? 0xffffffffu : 0xff000000u;
            score[0 * n + p] = (x < 6) ? 0.95f : 0.2f;
            score[1 * n + p] = (x >= 18) ? 0.95f : 0.2f;
            score[2 * n + p] = (x >= 6 && x < 18) ? 0.95f : 0.2f;
        }
    }
    sphere_graph_cut_seams(3, w, h, pixels.data(), valid.data(), score.data(), grad.data(), labels.data(), 2);
    int frame2Count = 0;
    for (int p = 0; p < n; ++p) if (labels[p] == 2) frame2Count++;
    assert(frame2Count > 0);
    std::cout << "[PASS] testGraphCutTripleJunction (frame2 claimed " << frame2Count << " px)\n";

    // Normalized Convolution border-halo check: a constant 0.6 image covering half
    // the sphere must have zero halo overshoot/undershoot at its mask boundary.
    const int mw = 32, mh = 16, mn = mw * mh;
    auto* mb = sphere_mb_create(mw, mh, 4);
    std::vector<float> r(mn, 0.6f), g(mn, 0.6f), b(mn, 0.6f), sw(mn, 1.0f);
    std::vector<uint8_t> mv(mn, 0);
    for (int y = 0; y < mh; ++y) {
        for (int x = 0; x < mw / 2; ++x) mv[y * mw + x] = 1;
    }
    sphere_mb_feed(mb, r.data(), g.data(), b.data(), mv.data(), sw.data());
    std::vector<float> outR(mn), outG(mn), outB(mn);
    sphere_mb_blend(mb, outR.data(), outG.data(), outB.data());
    sphere_mb_destroy(mb);
    for (int y = 2; y < mh - 2; ++y) {
        for (int x = 0; x < mw / 2; ++x) {
            assert(std::abs(outR[y * mw + x] - 0.6f) < 1e-3f);
        }
    }
    std::cout << "[PASS] testNormalizedConvolutionNoBorderHalo\n";

    // Brown-Conrady roundtrip (distort -> undistort)
    double xd = 0.0, yd = 0.0, xu = 0.0, yu = 0.0;
    sphere_distort_point(0.35, -0.25, -0.22, 0.06, -0.01, 0.002, -0.001, &xd, &yd);
    sphere_undistort_point(xd, yd, -0.22, 0.06, -0.01, 0.002, -0.001, &xu, &yu);
    assert(std::abs(xu - 0.35) < 1e-6 && std::abs(yu - (-0.25)) < 1e-6);
    std::cout << "[PASS] testBrownConradyRoundtrip\n";
}

static void testFeaturesAndSeamFlow() {
    // 1) Create a rich textured 160x120 synthetic image and a shifted/rotated copy.
    const int w = 160, h = 120;
    std::vector<uint8_t> imgA(w * h, 0), imgB(w * h, 0);
    auto synth = [&](float x, float y) -> uint8_t {
        float v = 128.0f
            + 55.0f * std::sin(x * 0.23f) * std::cos(y * 0.19f)
            + 40.0f * std::sin((x * 0.41f + y * 0.37f))
            + 25.0f * (((static_cast<int>(x / 12) + static_cast<int>(y / 12)) & 1) ? 1.0f : -1.0f);
        return static_cast<uint8_t>(std::clamp(static_cast<int>(v), 0, 255));
    };
    const float shiftX = 6.0f, shiftY = -4.0f;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            imgA[y * w + x] = synth(static_cast<float>(x), static_cast<float>(y));
            imgB[y * w + x] = synth(static_cast<float>(x) - shiftX, static_cast<float>(y) - shiftY);
        }
    }

    const int maxFeat = 400;
    std::vector<float> xyA(maxFeat * 2), xyB(maxFeat * 2);
    std::vector<uint8_t> dA(maxFeat * 32), dB(maxFeat * 32);
    int nA = sphere_extract_features(imgA.data(), w, h, maxFeat, 4, xyA.data(), dA.data());
    int nB = sphere_extract_features(imgB.data(), w, h, maxFeat, 4, xyB.data(), dB.data());
    assert(nA >= 40 && nB >= 40);

    std::vector<int32_t> mA(nA), mB(nA);
    // The shift is 1.8 degrees of azimuth and 1.2 degrees of elevation.
    auto directions = [](const std::vector<float>& xy, int count) {
        std::vector<double> out;
        for (int i = 0; i < count; ++i) {
            double az = xy[i * 2] * 0.3 * kPi / 180.0, el = xy[i * 2 + 1] * 0.3 * kPi / 180.0;
            out.insert(out.end(), {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)});
        }
        return out;
    };
    const auto dirA = directions(xyA, nA), dirB = directions(xyB, nB);
    auto match = [&](double elevation, double azimuth) {
        return sphere_match_in_window(nA, dA.data(), dirA.data(), nB, dB.data(), dirB.data(),
                                      elevation, azimuth, 0.80f, 64, mA.data(), mB.data());
    };
    // Nothing outside the window is returned, however similar it looks.
    for (int i = 0, n = match(0.5, 3.0); i < n; ++i) {
        assert(std::abs(xyB[mB[i] * 2 + 1] - xyA[mA[i] * 2 + 1]) * 0.3 < 0.51);
    }
    int nMatch = match(3.0, 3.0);
    assert(nMatch >= 20);
    int correct = 0;
    for (int i = 0; i < nMatch; ++i) {
        float dx = xyB[mB[i] * 2] - xyA[mA[i] * 2];
        float dy = xyB[mB[i] * 2 + 1] - xyA[mA[i] * 2 + 1];
        if (std::abs(dx - shiftX) < 2.0f && std::abs(dy - shiftY) < 2.0f) correct++;
    }
    assert(correct >= 15);
    std::cout << "[PASS] testFeaturesAndMatcher (nA=" << nA << ", nB=" << nB << ", matches=" << nMatch << ", correct=" << correct << ")\n";

    // 2) Pyramidal Lucas-Kanade seam flow recovery: secondary(x + dx, y + dy) = primary(x, y)
    const int fw = 96, fh = 48, fn = fw * fh;
    std::vector<uint8_t> pri(fn), sec(fn), band(fn, 0);
    const float trueDx = 2.5f, trueDy = -1.5f;
    for (int y = 0; y < fh; ++y) {
        for (int x = 0; x < fw; ++x) {
            pri[y * fw + x] = synth(static_cast<float>(x) * 1.5f, static_cast<float>(y) * 1.5f);
            sec[y * fw + x] = synth((static_cast<float>(x) - trueDx) * 1.5f, (static_cast<float>(y) - trueDy) * 1.5f);
            if (x >= 36 && x <= 60 && y >= 10 && y <= 38) band[y * fw + x] = 1;
        }
    }
    std::vector<float> outDx(fn), outDy(fn);
    float meanMag = 0.0f;
    int active = sphere_estimate_seam_flow(pri.data(), sec.data(), band.data(), fw, fh, 5.0f, outDx.data(), outDy.data(), &meanMag);
    assert(active > 200);
    // Check center of band
    int cp = 24 * fw + 48;
    assert(std::abs(outDx[cp] - trueDx) < 0.6f);
    assert(std::abs(outDy[cp] - trueDy) < 0.6f);
    std::cout << "[PASS] testSeamFlowPyrLK (est=" << outDx[cp] << "," << outDy[cp] << " vs " << trueDx << "," << trueDy << ")\n";
}

int main() {
    std::cout << "Testing " << sphere_core_version() << "...\n";
    testVignette();
    testGraphCut();
    testGraphCutTripleJunctionAndBorderHalo();
    testMultiBandAndNadir();
    testRansacAndJointBA();
    testFeaturesAndSeamFlow();
    std::cout << "ALL C++17 CORE TESTS PASSED!\n";
    return 0;
}
