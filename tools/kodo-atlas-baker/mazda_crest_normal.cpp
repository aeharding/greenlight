// SPDX-License-Identifier: GPL-3.0-or-later
// Greenlight OS — Sculpted Low-Profile Mazda Crest 3D Normal & Chamfer Map Baker
//
// Deterministically bakes the 384x308 analytical 3D surface normal + machined chamfer
// + 6x6 supersampled anti-aliased coverage texture from `MazdaEmblemSDF`:
//   R = nx * 0.5 + 0.5  (+X right)
//   G = ny * 0.5 + 0.5  (+Y up, Cartesian)
//   B = bevel_band      (machined chamfer edge + subtle center spine ridge)
//   A = aa_mask         (6x6 supersampled silhouette coverage)
//
// Emits:
//   - `--out-rle <path>`: Compact zero-dependency lossless RGBA32 RLE (`GLNR`) embedded
//     directly in `greenlight-kodo` (preserves a full 3-pixel normal/bevel halo around every
//     A>0 pixel for clean GL_LINEAR filtering while collapsing far transparent background).
//   - `--out-png <path>` (optional): Full-field 8-bit RGBA PNG for visual inspection & parity.

#include "mazda_emblem_sdf.hpp"

#include <png.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

using greenlight_emblem::MazdaEmblemSDF;
using greenlight_emblem::Vec2;
using greenlight_emblem::Vec3;
using greenlight_emblem::clampd;
using greenlight_emblem::normalize3;
using greenlight_emblem::smoothstep;

constexpr int kWidth = 384;
constexpr int kHeight = 308;
constexpr double kSpanX = 1.62;
constexpr double kSpanY = kSpanX * (static_cast<double>(kHeight) / static_cast<double>(kWidth));
constexpr double kPxSize = kSpanX / static_cast<double>(kWidth);
constexpr int kHaloRadiusPx = 3;

inline uint8_t enc_u8(double v) {
    long iv = std::lround(clampd(v, 0.0, 1.0) * 255.0);
    return static_cast<uint8_t>(std::max(0L, std::min(255L, iv)));
}

struct Rgba8 {
    uint8_t r = 128, g = 128, b = 0, a = 0;
    bool operator==(const Rgba8& o) const {
        return r == o.r && g == o.g && b == o.b && a == o.a;
    }
};

struct SampleResult {
    Vec3 normal;
    double bevel = 0.0;
    double cov = 0.0;
};

SampleResult eval_sample(const MazdaEmblemSDF& sdf, double x, double y) {
    const double d = sdf.eval({x, y});
    const double aa = std::max(kPxSize * 0.45, 0.0012);
    const double cov = smoothstep(-aa, aa, d);

    // Unclamped SDF central-difference gradient across d = 0 (zero edge kink + valid halo).
    const double eps = 0.0022;
    const double dx = (sdf.eval({x + eps, y}) - sdf.eval({x - eps, y})) / (2.0 * eps);
    const double dy = (sdf.eval({x, y + eps}) - sdf.eval({x, y - eps})) / (2.0 * eps);
    const double grad_len = std::sqrt(dx * dx + dy * dy);

    const double dc = std::max(d, 0.0);
    const double chamfer_slope = 2.05 * std::exp(-dc / 0.0115);
    const double crown_slope = 0.24 * std::pow(clampd(dc / 0.068, 0.01, 1.0), -0.18);
    const double slope = (d >= 0.0) ? (chamfer_slope + crown_slope) : 2.25;

    const Vec3 n = normalize3({-dx * slope, -dy * slope, 1.0});

    const double edge_band = std::exp(-std::pow(dc / 0.0165, 1.75));
    const double spine_hint =
        0.24 * smoothstep(0.024, 0.056, dc) * clampd(1.0 - grad_len, 0.0, 1.0);
    const double bevel = clampd(edge_band + spine_hint, 0.0, 1.0);

    return {n, bevel, cov};
}

std::vector<Rgba8> bake_normal_map(const MazdaEmblemSDF& sdf) {
    std::vector<Rgba8> pixels(static_cast<size_t>(kWidth) * static_cast<size_t>(kHeight));
    const unsigned int hw = std::thread::hardware_concurrency();
    const unsigned int nthreads = std::max(1u, std::min(hw == 0 ? 4u : hw, 16u));

    auto worker = [&](unsigned int tid) {
        for (int py = static_cast<int>(tid); py < kHeight; py += static_cast<int>(nthreads)) {
            const double cy =
                (0.5 - (static_cast<double>(py) + 0.5) / static_cast<double>(kHeight)) * kSpanY;
            for (int px = 0; px < kWidth; ++px) {
                const double cx =
                    ((static_cast<double>(px) + 0.5) / static_cast<double>(kWidth) - 0.5) * kSpanX;
                const double d_center = sdf.eval({cx, cy});

                int ss = 1;
                if (d_center >= -0.025 && d_center <= 0.030) {
                    ss = 6;
                } else if (d_center > 0.030) {
                    ss = 3;
                } else if (d_center >= -0.055) {
                    ss = 2;
                }

                Vec3 n_sum{0.0, 0.0, 0.0};
                double bevel_sum = 0.0;
                double cov_sum = 0.0;
                for (int sy = 0; sy < ss; ++sy) {
                    const double oy =
                        ((static_cast<double>(sy) + 0.5) / static_cast<double>(ss) - 0.5) * kPxSize;
                    for (int sx = 0; sx < ss; ++sx) {
                        const double ox =
                            ((static_cast<double>(sx) + 0.5) / static_cast<double>(ss) - 0.5) *
                            kPxSize;
                        const SampleResult r = eval_sample(sdf, cx + ox, cy - oy);
                        n_sum = n_sum + r.normal;
                        bevel_sum += r.bevel;
                        cov_sum += r.cov;
                    }
                }
                const double inv_cnt = 1.0 / static_cast<double>(ss * ss);
                const Vec3 n_final = normalize3(n_sum);
                const double bevel_final = bevel_sum * inv_cnt;
                const double cov_final = cov_sum * inv_cnt;

                pixels[static_cast<size_t>(py) * kWidth + static_cast<size_t>(px)] = {
                    enc_u8(n_final.x * 0.5 + 0.5),
                    enc_u8(n_final.y * 0.5 + 0.5),
                    enc_u8(bevel_final),
                    enc_u8(cov_final),
                };
            }
        }
    };

    std::vector<std::thread> pool;
    pool.reserve(nthreads);
    for (unsigned int t = 0; t < nthreads; ++t) pool.emplace_back(worker, t);
    for (auto& th : pool) th.join();
    return pixels;
}

// Keep exact normal/bevel values on every A>0 pixel and a full `kHaloRadiusPx`-pixel
// Chebyshev halo around them (for clean GL_LINEAR sampling at the silhouette), while
// normalizing distant unreachable transparent pixels to neutral `(128, 128, 0, 0)` for RLE.
std::vector<Rgba8> trim_far_transparent_halo(const std::vector<Rgba8>& src) {
    std::vector<Rgba8> out(src.size(), Rgba8{128, 128, 0, 0});
    for (int py = 0; py < kHeight; ++py) {
        const int y0 = std::max(0, py - kHaloRadiusPx);
        const int y1 = std::min(kHeight - 1, py + kHaloRadiusPx);
        for (int px = 0; px < kWidth; ++px) {
            const int x0 = std::max(0, px - kHaloRadiusPx);
            const int x1 = std::min(kWidth - 1, px + kHaloRadiusPx);
            bool near_opaque = false;
            for (int ny = y0; ny <= y1 && !near_opaque; ++ny) {
                const size_t row = static_cast<size_t>(ny) * kWidth;
                for (int nx = x0; nx <= x1; ++nx) {
                    if (src[row + static_cast<size_t>(nx)].a > 0) {
                        near_opaque = true;
                        break;
                    }
                }
            }
            if (near_opaque) {
                const size_t idx = static_cast<size_t>(py) * kWidth + static_cast<size_t>(px);
                out[idx] = src[idx];
            }
        }
    }
    return out;
}

// Lossless RGBA32 RLE format (`GLNR`):
//   Header (8 B): "GLNR" + u16 LE width + u16 LE height
//   Stream:
//     tag in 0x80..=0xFF: repeat run of (tag & 0x7F) + 2 copies (2..=129) of next 4 bytes
//     tag in 0x00..=0x7F: literal run of tag + 1 pixels (1..=128) = next (tag+1)*4 bytes
std::vector<uint8_t> encode_glnr_rle(const std::vector<Rgba8>& pixels) {
    std::vector<uint8_t> out;
    out.reserve(pixels.size() * 2);
    out.push_back('G');
    out.push_back('L');
    out.push_back('N');
    out.push_back('R');
    out.push_back(static_cast<uint8_t>(kWidth & 0xFF));
    out.push_back(static_cast<uint8_t>((kWidth >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(kHeight & 0xFF));
    out.push_back(static_cast<uint8_t>((kHeight >> 8) & 0xFF));

    const size_t n = pixels.size();
    size_t i = 0;
    while (i < n) {
        size_t run = 1;
        while (i + run < n && run < 129 && pixels[i + run] == pixels[i]) {
            ++run;
        }
        if (run >= 2) {
            out.push_back(static_cast<uint8_t>(0x80u | static_cast<uint8_t>(run - 2)));
            const Rgba8& p = pixels[i];
            out.push_back(p.r);
            out.push_back(p.g);
            out.push_back(p.b);
            out.push_back(p.a);
            i += run;
        } else {
            const size_t lit_start = i;
            size_t lit = 0;
            while (i < n && lit < 128) {
                if (i + 1 < n && pixels[i + 1] == pixels[i]) {
                    break;
                }
                ++i;
                ++lit;
            }
            out.push_back(static_cast<uint8_t>(lit - 1));
            for (size_t k = 0; k < lit; ++k) {
                const Rgba8& p = pixels[lit_start + k];
                out.push_back(p.r);
                out.push_back(p.g);
                out.push_back(p.b);
                out.push_back(p.a);
            }
        }
    }
    return out;
}

bool write_bytes(const std::string& path, const std::vector<uint8_t>& bytes) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
        std::fprintf(stderr, "Failed to open for write: %s\n", path.c_str());
        return false;
    }
    const bool ok = std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
    std::fclose(f);
    if (!ok) {
        std::fprintf(stderr, "Short write: %s\n", path.c_str());
    }
    return ok;
}

bool write_rgba_png(const std::string& path, const std::vector<Rgba8>& pixels) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
        std::fprintf(stderr, "Failed to open PNG for write: %s\n", path.c_str());
        return false;
    }
    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png) {
        std::fclose(f);
        return false;
    }
    png_infop info = png_create_info_struct(png);
    if (!info) {
        png_destroy_write_struct(&png, nullptr);
        std::fclose(f);
        return false;
    }
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_write_struct(&png, &info);
        std::fclose(f);
        return false;
    }
    png_init_io(png, f);
    png_set_compression_level(png, 9);
    png_set_IHDR(png, info, static_cast<png_uint_32>(kWidth), static_cast<png_uint_32>(kHeight), 8,
                 PNG_COLOR_TYPE_RGBA, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT,
                 PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);

    std::vector<png_bytep> row_ptrs(static_cast<size_t>(kHeight));
    const auto* raw = reinterpret_cast<const uint8_t*>(pixels.data());
    for (int y = 0; y < kHeight; ++y) {
        row_ptrs[static_cast<size_t>(y)] =
            const_cast<png_bytep>(raw + static_cast<size_t>(y) * kWidth * 4);
    }
    png_write_image(png, row_ptrs.data());
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    std::fclose(f);
    return true;
}

} // namespace

int main(int argc, char** argv) {
    std::string out_rle;
    std::string out_png;

    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        const std::string v = argv[i + 1];
        if (a == "--out-rle") out_rle = v;
        else if (a == "--out-png") out_png = v;
    }
    if (out_rle.empty() && out_png.empty()) {
        std::fprintf(stderr, "Usage: %s --out-rle <file.rle> [--out-png <file.png>]\n", argv[0]);
        return 1;
    }

    MazdaEmblemSDF sdf;
    const std::vector<Rgba8> full = bake_normal_map(sdf);

    uint8_t min_r = 255, max_r = 0, min_g = 255, max_g = 0, min_b = 255, max_b = 0;
    size_t opaque = 0, aa = 0;
    for (const Rgba8& p : full) {
        min_r = std::min(min_r, p.r);
        max_r = std::max(max_r, p.r);
        min_g = std::min(min_g, p.g);
        max_g = std::max(max_g, p.g);
        min_b = std::min(min_b, p.b);
        max_b = std::max(max_b, p.b);
        if (p.a == 255) ++opaque;
        else if (p.a > 0) ++aa;
    }
    std::printf("[CREST-NORMAL] Baked %dx%d | R:[%u..%u] G:[%u..%u] B:[%u..%u] | opaque=%zu aa=%zu\n",
                kWidth, kHeight, min_r, max_r, min_g, max_g, min_b, max_b, opaque, aa);

    if (!out_png.empty()) {
        if (!write_rgba_png(out_png, full)) return 1;
        std::printf("[CREST-NORMAL] Wrote PNG: %s\n", out_png.c_str());
    }
    if (!out_rle.empty()) {
        const std::vector<Rgba8> trimmed = trim_far_transparent_halo(full);
        const std::vector<uint8_t> rle = encode_glnr_rle(trimmed);
        if (!write_bytes(out_rle, rle)) return 1;
        std::printf("[CREST-NORMAL] Wrote RLE (%zu B, %.1f%% of raw %d B): %s\n", rle.size(),
                    100.0 * static_cast<double>(rle.size()) / static_cast<double>(kWidth * kHeight * 4),
                    kWidth * kHeight * 4, out_rle.c_str());
    }
    return 0;
}
