#include "sphere_core.h"
#include "sphere_internal.h"

#include <algorithm>
#include <memory>
#include <new>
#include <vector>

#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#if defined(__ARM_NEON)
#define STBI_NEON
#endif
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-function"
#endif
#include "stb_image.h"
#if defined(__clang__)
#pragma clang diagnostic pop
#endif

namespace {

/// Stored pixel shown at (x, y) of the upright photo; w and h are stored sizes.
inline void storedPosition(int orientation, int x, int y, int w, int h, int& sx, int& sy) {
    switch (orientation) {
        case 2: sx = w - 1 - x; sy = y; break;
        case 3: sx = w - 1 - x; sy = h - 1 - y; break;
        case 4: sx = x; sy = h - 1 - y; break;
        case 5: sx = y; sy = x; break;
        case 6: sx = y; sy = h - 1 - x; break;
        case 7: sx = w - 1 - y; sy = h - 1 - x; break;
        case 8: sx = w - 1 - y; sy = x; break;
        default: sx = x; sy = y; break;
    }
}

}  // namespace

extern "C" {

SphereImage* sphere_image_decode_jpeg(
    const uint8_t* data, int32_t length, int32_t exif_orientation, int32_t min_long_edge) {
    if (!data || length <= 0) return nullptr;
    int fullW = 0, fullH = 0, channels = 0;
    std::unique_ptr<stbi_uc, void (*)(void*)> full(
        stbi_load_from_memory(data, length, &fullW, &fullH, &channels, 3), stbi_image_free);
    if (!full) return nullptr;

    int factor = 1;
    while (min_long_edge > 0 && std::max(fullW, fullH) / (factor * 2) >= min_long_edge) factor *= 2;
    const int w = std::max(1, fullW / factor);
    const int h = std::max(1, fullH / factor);
    const bool swapped = exif_orientation >= 5 && exif_orientation <= 8;
    try {
        auto image = std::make_unique<SphereImage>();
        image->width = swapped ? h : w;
        image->height = swapped ? w : h;
        image->rgb.resize(static_cast<size_t>(w) * h * 3);
        uint8_t* out = image->rgb.data();
        const int area = factor * factor;
        for (int y = 0; y < image->height; ++y) {
            for (int x = 0; x < image->width; ++x) {
                int sx = 0, sy = 0;
                storedPosition(exif_orientation, x, y, w, h, sx, sy);
                int sum[3] = {0, 0, 0};
                for (int by = 0; by < factor; ++by) {
                    const uint8_t* p = full.get() +
                        (static_cast<size_t>(sy * factor + by) * fullW + sx * factor) * 3;
                    for (int bx = 0; bx < factor; ++bx, p += 3) {
                        sum[0] += p[0];
                        sum[1] += p[1];
                        sum[2] += p[2];
                    }
                }
                for (int c = 0; c < 3; ++c) *out++ = static_cast<uint8_t>((sum[c] + area / 2) / area);
            }
        }
        return image.release();
    } catch (const std::bad_alloc&) {
        return nullptr;
    }
}

int32_t sphere_image_width(const SphereImage* image) { return image ? image->width : 0; }

int32_t sphere_image_height(const SphereImage* image) { return image ? image->height : 0; }

void sphere_image_free(SphereImage* image) { delete image; }

int32_t sphere_image_extract_features(
    const SphereImage* image, int32_t long_edge, int32_t max_features, int32_t grid_buckets,
    float* out_xy, uint8_t* out_desc_32b) {
    if (!image || long_edge <= 0) return 0;
    const int w = image->width, h = image->height;
    const int longest = std::max(w, h);
    const int edge = std::min<int>(long_edge, longest);
    const int gw = std::max(2, static_cast<int>(static_cast<int64_t>(w) * edge / longest));
    const int gh = std::max(2, static_cast<int>(static_cast<int64_t>(h) * edge / longest));
    try {
        std::vector<uint8_t> gray(static_cast<size_t>(gw) * gh);
        for (int y = 0; y < gh; ++y) {
            const int y0 = static_cast<int>(static_cast<int64_t>(y) * h / gh);
            const int y1 = std::max(y0 + 1, static_cast<int>(static_cast<int64_t>(y + 1) * h / gh));
            for (int x = 0; x < gw; ++x) {
                const int x0 = static_cast<int>(static_cast<int64_t>(x) * w / gw);
                const int x1 = std::max(x0 + 1, static_cast<int>(static_cast<int64_t>(x + 1) * w / gw));
                uint32_t sum = 0;
                for (int sy = y0; sy < y1; ++sy) {
                    const uint8_t* p = &image->rgb[(static_cast<size_t>(sy) * w + x0) * 3];
                    for (int sx = x0; sx < x1; ++sx, p += 3) {
                        sum += (77u * p[0] + 150u * p[1] + 29u * p[2]) >> 8;
                    }
                }
                gray[static_cast<size_t>(y) * gw + x] =
                    static_cast<uint8_t>(sum / static_cast<uint32_t>((y1 - y0) * (x1 - x0)));
            }
        }
        const int count = sphere_extract_features(
            gray.data(), gw, gh, max_features, grid_buckets, out_xy, out_desc_32b);
        // Pixel centers, not corners, keep their position when scaling.
        const float scaleX = static_cast<float>(w) / gw;
        const float scaleY = static_cast<float>(h) / gh;
        for (int i = 0; i < count; ++i) {
            out_xy[i * 2] = (out_xy[i * 2] + 0.5f) * scaleX - 0.5f;
            out_xy[i * 2 + 1] = (out_xy[i * 2 + 1] + 0.5f) * scaleY - 0.5f;
        }
        return count;
    } catch (const std::bad_alloc&) {
        return 0;
    }
}

}  // extern "C"
