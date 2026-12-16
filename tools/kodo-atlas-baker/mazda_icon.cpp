// Greenlight OS — Smooth-Satin Silver Mazda CarPlay OEM Return Icon Renderer
//
// Renders the sculpted satin-silver Mazda "Flying M" emblem on flat #05070B
// obsidian with metallic specular bevel and Apple CarPlay squircle-safe padding
// at 120x120, 180x180, and 256x256 (6x6 supersampled analytical SDF).
//
// Encodes deterministic 8-bit indexed PNGs (color_type = 3, PLTE = 16 colors,
// index 0 = #05070B) using optimal per-filter libpng compression so all three
// OEM icons stay comfortably under the 8,633 B IPv6+HAP TCP IW10 budget for
// single-RTT CarPlay GET /info delivery.

#include <png.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr uint8_t kObsidianR = 5;
constexpr uint8_t kObsidianG = 7;
constexpr uint8_t kObsidianB = 11;
constexpr size_t kPaletteSize = 16;

struct Vec2 {
    double x = 0.0, y = 0.0;
    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
};

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
};

struct Rgb8 {
    uint8_t r = 0, g = 0, b = 0;
    uint32_t packed() const {
        return (static_cast<uint32_t>(r) << 16) | (static_cast<uint32_t>(g) << 8) |
               static_cast<uint32_t>(b);
    }
    bool operator==(const Rgb8& o) const { return r == o.r && g == o.g && b == o.b; }
};

inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
inline Vec3 mix3(const Vec3& a, const Vec3& b, double t) { return a * (1.0 - t) + b * t; }
inline double smoothstep(double e0, double e1, double x) {
    double t = clampd((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
inline double luma(const Rgb8& c) {
    return 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b;
}

inline Vec3 normalize3(const Vec3& v) {
    double l = std::sqrt(dot(v, v));
    return (l > 1e-12) ? (v * (1.0 / l)) : Vec3{0.0, 0.0, 1.0};
}

// High-density closed polyline sampled from exact symmetric cubic Beziers.
// Dense sampling (96 segs per cubic) gives sub-0.0001 precision for analytical SDF & normals.
struct PolyContour {
    std::vector<Vec2> pts;

    void add_cubic(Vec2 p0, Vec2 c1, Vec2 c2, Vec2 p1, int steps = 96) {
        if (pts.empty()) pts.push_back(p0);
        for (int i = 1; i <= steps; ++i) {
            double t = static_cast<double>(i) / steps;
            double u = 1.0 - t;
            Vec2 p = p0 * (u * u * u) +
                     c1 * (3.0 * u * u * t) +
                     c2 * (3.0 * u * t * t) +
                     p1 * (t * t * t);
            pts.push_back(p);
        }
    }

    // Exact signed distance: positive INSIDE polygon, negative OUTSIDE.
    double signed_distance(const Vec2& p) const {
        size_t n = pts.size();
        double min_d2 = 1e30;
        bool inside = false;
        for (size_t i = 0, j = n - 1; i < n; j = i++) {
            const Vec2& a = pts[j];
            const Vec2& b = pts[i];
            Vec2 ab = b - a;
            Vec2 ap = p - a;
            double ab2 = dot(ab, ab);
            double t = (ab2 > 1e-18) ? clampd(dot(ap, ab) / ab2, 0.0, 1.0) : 0.0;
            Vec2 d = ap - ab * t;
            double d2 = dot(d, d);
            if (d2 < min_d2) min_d2 = d2;

            // Even-odd ray crossing
            if (((a.y > p.y) != (b.y > p.y)) &&
                (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)) {
                inside = !inside;
            }
        }
        double dist = std::sqrt(min_d2);
        return inside ? dist : -dist;
    }
};

struct MazdaEmblemSDF {
    PolyContour outer;
    PolyContour top_hole;
    PolyContour bot_hole;

    MazdaEmblemSDF() {
        // --------------------------------------------------------------------
        // 1. Outer Sculpted Horizontal Shield-Oval (aspect ~1.25:1, CarPlay squircle-safe)
        // Wider across upper third, sleek taut crown & chin, subtly tapered lower flanks.
        // --------------------------------------------------------------------
        {
            outer.add_cubic({0.000,  0.575}, { 0.375,  0.575}, { 0.688,  0.472}, { 0.728,  0.125});
            outer.add_cubic({0.728,  0.125}, { 0.748, -0.228}, { 0.460, -0.575}, { 0.000, -0.575});
            outer.add_cubic({0.000, -0.575}, {-0.460, -0.575}, {-0.748, -0.228}, {-0.728,  0.125});
            outer.add_cubic({-0.728, 0.125}, {-0.688,  0.472}, {-0.375,  0.575}, { 0.000,  0.575});
        }

        // --------------------------------------------------------------------
        // 2. Upper Gull-Wing V-Bowl Cutout
        // Smooth organic sweep into upper-shoulder cusps with authentic Mazda wing arch.
        // --------------------------------------------------------------------
        {
            // Top inner arch flowing cleanly into tucked upper-right cusp
            top_hole.add_cubic({0.000,  0.482}, { 0.305,  0.482}, { 0.525,  0.422}, { 0.588,  0.308});
            // Upper surface of right wing soaring smoothly inward & down to central V-cleft
            top_hole.add_cubic({0.588,  0.308}, { 0.380,  0.345}, { 0.145,  0.195}, { 0.000, -0.078});
            // Mirror left wing upper surface
            top_hole.add_cubic({0.000, -0.078}, {-0.145,  0.195}, {-0.380,  0.345}, {-0.588,  0.308});
            // Mirror top inner arch
            top_hole.add_cubic({-0.588, 0.308}, {-0.525,  0.422}, {-0.305,  0.482}, { 0.000,  0.482});
        }

        // --------------------------------------------------------------------
        // 3. Lower Continuous Horseshoe / Wing-Under Cutout
        // Smooth graceful transition from wing underside into inner oval flanks (zero step seam!),
        // wrapping cleanly under the taut floating V-tip.
        // --------------------------------------------------------------------
        {
            // Underside of right wing sweeping up to right wing-pit with organic arch
            bot_hole.add_cubic({0.000, -0.285}, { 0.155,  0.030}, { 0.365,  0.220}, { 0.572,  0.188});
            // Smooth tucked fillet flowing down into right inner oval flank
            bot_hole.add_cubic({0.572,  0.188}, { 0.625,  0.178}, { 0.630,  0.065}, { 0.618, -0.025});
            // Right inner flank curving smoothly down to bottom inner chin
            bot_hole.add_cubic({0.618, -0.025}, { 0.592, -0.268}, { 0.365, -0.476}, { 0.000, -0.476});
            // Left inner flank mirror back up
            bot_hole.add_cubic({0.000, -0.476}, {-0.365, -0.476}, {-0.592, -0.268}, {-0.618, -0.025});
            bot_hole.add_cubic({-0.618, -0.025}, {-0.630, 0.065}, {-0.625,  0.178}, {-0.572,  0.188});
            // Underside of left wing back down to taut central V-tip
            bot_hole.add_cubic({-0.572,  0.188}, {-0.365,  0.220}, {-0.155,  0.030}, { 0.000, -0.285});
        }
    }

    // Signed distance to the satin-silver emblem: positive INSIDE metal, negative OUTSIDE.
    double eval(const Vec2& p) const {
        double d_out = outer.signed_distance(p);
        double d_top = top_hole.signed_distance(p);
        double d_bot = bot_hole.signed_distance(p);
        // Inside outer AND outside both holes
        return std::min({d_out, -d_top, -d_bot});
    }

    // Sculpted 3D metallic bevel height field z(p) inside the emblem
    double height_profile(const Vec2& p) const {
        double d = eval(p);
        if (d <= 0.0) return 0.0;
        // Crisp machined chamfer edge (0..0.022) transitioning into a sleek chiseled center spine
        double bevel = smoothstep(0.0, 0.022, d) * 0.015;
        double ridge = std::pow(clampd(d / 0.068, 0.0, 1.0), 0.72) * 0.032;
        return bevel + ridge;
    }
};

Vec3 shade_pixel(const MazdaEmblemSDF& sdf, double x, double y, double px_size) {
    // 1. Flat #05070B obsidian base (RGB 5, 7, 11) so the outer squircle canvas compresses
    // into pure zero-entropy runs with razor-sharp contrast against the silver emblem.
    const Vec3 bg{kObsidianR / 255.0, kObsidianG / 255.0, kObsidianB / 255.0};

    // Anti-aliased coverage across the exact analytical SDF boundary
    double d = sdf.eval({x, y});
    double aa = std::max(px_size * 0.55, 0.0015);
    double cov = smoothstep(-aa, aa, d);
    if (cov <= 0.0005) {
        return bg;
    }

    // 2. Compute exact 3D beveled prism surface normal via finite differences
    const double eps = 0.0028;
    double hx1 = sdf.height_profile({x + eps, y});
    double hx0 = sdf.height_profile({x - eps, y});
    double hy1 = sdf.height_profile({x, y + eps});
    double hy0 = sdf.height_profile({x, y - eps});

    double gx = (hx1 - hx0) / (2.0 * eps);
    double gy = (hy1 - hy0) / (2.0 * eps);
    Vec3 N = normalize3({-gx, -gy, 1.0});
    Vec3 V{0.0, 0.0, 1.0};

    // 3. Studio metallic reflection environment (automotive smooth satin silver/titanium)
    // Reflected direction R = 2(N·V)N - V
    double ndv = clampd(dot(N, V), 0.0, 1.0);
    Vec3 R = normalize3(N * (2.0 * ndv) - V);

    // Studio softbox horizon ramp along rotated reflection vector (upper-left to lower-right diagonal!)
    double env_coord = R.y * 0.78 - R.x * 0.52 + (y * 0.35 - x * 0.22);
    // Multi-band metallic reflection: satin machined silver/titanium (never blown-out white)
    Vec3 dark_steel{0.27, 0.30, 0.35};
    Vec3 mid_silver{0.64, 0.68, 0.74};
    Vec3 bright_silver{0.86, 0.89, 0.94};
    Vec3 cool_rim{0.46, 0.51, 0.59};

    Vec3 env;
    if (env_coord > 0.10) {
        double t = smoothstep(0.10, 0.72, env_coord);
        env = mix3(mid_silver, bright_silver, t);
    } else if (env_coord > -0.24) {
        double t = smoothstep(-0.24, 0.10, env_coord);
        env = mix3(dark_steel, mid_silver, t);
    } else {
        double t = smoothstep(-0.78, -0.24, env_coord);
        env = mix3(cool_rim, dark_steel, t);
    }

    // Dual directional specular highlights (key upper-left + crisp cool rim lower-right)
    Vec3 L1 = normalize3({-0.52, 0.72, 0.64});
    Vec3 H1 = normalize3(L1 + V);
    double diff1 = clampd(dot(N, L1), 0.0, 1.0);
    double spec1 = std::pow(clampd(dot(N, H1), 0.0, 1.0), 32.0);
    double spec1_tight = std::pow(clampd(dot(N, H1), 0.0, 1.0), 110.0);

    Vec3 L2 = normalize3({0.58, -0.56, 0.58});
    Vec3 H2 = normalize3(L2 + V);
    double diff2 = clampd(dot(N, L2), 0.0, 1.0);
    double spec2 = std::pow(clampd(dot(N, H2), 0.0, 1.0), 26.0);

    // Fresnel boost along grazing bevel slopes
    double fresnel = std::pow(1.0 - ndv, 3.0);

    // Combine smooth satin-silver diffuse, metallic reflection, and specular bevel
    Vec3 metal = env * (0.65 + 0.28 * diff1 + 0.13 * diff2);
    metal = metal + Vec3{0.96, 0.98, 1.00} * (spec1 * 0.30 + spec1_tight * 0.28);
    metal = metal + Vec3{0.76, 0.82, 0.92} * (spec2 * 0.20 + fresnel * 0.16);

    // Crisp hairline specular glint right along the outer/inner bevel shoulder
    double bevel_band = std::exp(-std::pow((d - 0.011) / 0.008, 2.0));
    double bevel_lit = clampd(dot(N, normalize3({-0.55, 0.75, 0.35})), 0.0, 1.0);
    metal = metal + Vec3{0.94, 0.97, 1.00} * (bevel_band * (0.08 + 0.20 * bevel_lit));

    metal.x = clampd(metal.x, 0.0, 1.0);
    metal.y = clampd(metal.y, 0.0, 1.0);
    metal.z = clampd(metal.z, 0.0, 1.0);

    return mix3(bg, metal, cov);
}

struct QuantizedImage {
    std::vector<Rgb8> palette;
    std::vector<uint8_t> indices;
    double psnr_db = 99.9;
};

QuantizedImage quantize_luma_palette(const std::vector<Rgb8>& pixels, size_t max_colors) {
    const Rgb8 bg{kObsidianR, kObsidianG, kObsidianB};
    std::map<uint32_t, uint64_t> counts;
    for (const Rgb8& p : pixels) {
        counts[p.packed()]++;
    }

    const bool has_bg = counts.erase(bg.packed()) > 0;
    struct ColorCount {
        Rgb8 color;
        uint64_t count;
        double lum;
    };
    std::vector<ColorCount> items;
    items.reserve(counts.size());
    for (const auto& kv : counts) {
        Rgb8 c{
            static_cast<uint8_t>((kv.first >> 16) & 0xFF),
            static_cast<uint8_t>((kv.first >> 8) & 0xFF),
            static_cast<uint8_t>(kv.first & 0xFF),
        };
        items.push_back({c, kv.second, luma(c)});
    }
    std::sort(items.begin(), items.end(), [](const ColorCount& a, const ColorCount& b) {
        if (a.lum != b.lum) return a.lum < b.lum;
        return a.color.packed() < b.color.packed();
    });

    const size_t n_fg = max_colors - (has_bg ? 1 : 0);
    std::vector<Rgb8> pal;
    if (has_bg) pal.push_back(bg);

    if (items.size() <= n_fg) {
        for (const auto& it : items) pal.push_back(it.color);
    } else {
        const double lo = items.front().lum;
        const double hi = items.back().lum;
        std::vector<std::array<double, 3>> seeds;
        seeds.reserve(n_fg);
        for (size_t j = 0; j < n_fg; ++j) {
            const double target = lo + (hi - lo) * (static_cast<double>(j) + 0.5) / n_fg;
            const ColorCount* best = &items.front();
            double best_diff = std::abs(best->lum - target);
            for (const auto& it : items) {
                const double diff = std::abs(it.lum - target);
                if (diff < best_diff) {
                    best_diff = diff;
                    best = &it;
                }
            }
            seeds.push_back({
                static_cast<double>(best->color.r),
                static_cast<double>(best->color.g),
                static_cast<double>(best->color.b),
            });
        }

        // 8 iterations of sqrt(count)-weighted 3D RGB k-means so specular highlights,
        // midtones, and anti-aliased edge ramps stay smooth and deterministic.
        for (int iter = 0; iter < 8; ++iter) {
            std::vector<std::array<double, 4>> sums(n_fg, {0.0, 0.0, 0.0, 0.0});
            for (const auto& it : items) {
                const double wt = std::sqrt(static_cast<double>(it.count));
                size_t best_j = 0;
                double best_d2 = 1e30;
                for (size_t j = 0; j < n_fg; ++j) {
                    const double dr = it.color.r - seeds[j][0];
                    const double dg = it.color.g - seeds[j][1];
                    const double db = it.color.b - seeds[j][2];
                    const double d2 = dr * dr + dg * dg + db * db;
                    if (d2 < best_d2) {
                        best_d2 = d2;
                        best_j = j;
                    }
                }
                sums[best_j][0] += it.color.r * wt;
                sums[best_j][1] += it.color.g * wt;
                sums[best_j][2] += it.color.b * wt;
                sums[best_j][3] += wt;
            }
            for (size_t j = 0; j < n_fg; ++j) {
                if (sums[j][3] > 0.0) {
                    seeds[j][0] = sums[j][0] / sums[j][3];
                    seeds[j][1] = sums[j][1] / sums[j][3];
                    seeds[j][2] = sums[j][2] / sums[j][3];
                }
            }
        }

        std::vector<Rgb8> fg_pal;
        fg_pal.reserve(n_fg);
        for (const auto& s : seeds) {
            Rgb8 c{
                static_cast<uint8_t>(std::lround(clampd(s[0], 0.0, 255.0))),
                static_cast<uint8_t>(std::lround(clampd(s[1], 0.0, 255.0))),
                static_cast<uint8_t>(std::lround(clampd(s[2], 0.0, 255.0))),
            };
            if (has_bg && c == bg) continue;
            if (std::find(fg_pal.begin(), fg_pal.end(), c) == fg_pal.end()) {
                fg_pal.push_back(c);
            }
        }
        std::sort(fg_pal.begin(), fg_pal.end(), [](const Rgb8& a, const Rgb8& b) {
            const double la = luma(a);
            const double lb = luma(b);
            if (la != lb) return la < lb;
            return a.packed() < b.packed();
        });
        pal.insert(pal.end(), fg_pal.begin(), fg_pal.end());
    }

    QuantizedImage out;
    out.palette = std::move(pal);
    out.indices.resize(pixels.size(), 0);

    double mse = 0.0;
    for (size_t i = 0; i < pixels.size(); ++i) {
        const Rgb8& c = pixels[i];
        size_t best_j = 0;
        int best_d2 = 1 << 30;
        for (size_t j = 0; j < out.palette.size(); ++j) {
            const int dr = static_cast<int>(c.r) - static_cast<int>(out.palette[j].r);
            const int dg = static_cast<int>(c.g) - static_cast<int>(out.palette[j].g);
            const int db = static_cast<int>(c.b) - static_cast<int>(out.palette[j].b);
            const int d2 = dr * dr + dg * dg + db * db;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_j = j;
            }
        }
        out.indices[i] = static_cast<uint8_t>(best_j);
        mse += static_cast<double>(best_d2);
    }
    mse /= static_cast<double>(pixels.size() * 3);
    out.psnr_db = (mse <= 0.0) ? 99.9 : (10.0 * std::log10((255.0 * 255.0) / mse));
    return out;
}

void png_vec_write(png_structp png, png_bytep data, png_size_t length) {
    auto* out = static_cast<std::vector<uint8_t>*>(png_get_io_ptr(png));
    out->insert(out->end(), data, data + length);
}

void png_vec_flush(png_structp /*png*/) {}

// Keep setjmp isolated from non-trivial C++ locals so g++ -O2 -Wall -Wextra -Werror
// never sees a clobbered automatic object across longjmp.
bool encode_indexed_png_with_filter(int size,
                                    const png_color* palette,
                                    int num_palette,
                                    png_bytep* row_ptrs,
                                    int filter_mask,
                                    std::vector<uint8_t>* out) {
    out->clear();
    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png) return false;
    png_infop info = png_create_info_struct(png);
    if (!info) {
        png_destroy_write_struct(&png, nullptr);
        return false;
    }
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_write_struct(&png, &info);
        return false;
    }
    png_set_write_fn(png, out, png_vec_write, png_vec_flush);
    png_set_compression_level(png, 9);
    png_set_filter(png, PNG_FILTER_TYPE_BASE, filter_mask);
    png_set_IHDR(png, info, static_cast<png_uint_32>(size), static_cast<png_uint_32>(size), 8,
                 PNG_COLOR_TYPE_PALETTE, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT,
                 PNG_FILTER_TYPE_DEFAULT);
    png_set_PLTE(png, info, palette, num_palette);
    png_write_info(png, info);
    png_write_image(png, row_ptrs);
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    return true;
}

bool encode_best_indexed_png(int size,
                             const QuantizedImage& qimg,
                             std::vector<uint8_t>* best_bytes) {
    std::vector<png_color> pal(qimg.palette.size());
    for (size_t i = 0; i < qimg.palette.size(); ++i) {
        pal[i].red = qimg.palette[i].r;
        pal[i].green = qimg.palette[i].g;
        pal[i].blue = qimg.palette[i].b;
    }
    std::vector<png_bytep> rows(static_cast<size_t>(size));
    for (int y = 0; y < size; ++y) {
        rows[static_cast<size_t>(y)] =
            const_cast<png_bytep>(&qimg.indices[static_cast<size_t>(y) * static_cast<size_t>(size)]);
    }

    constexpr std::array<int, 6> kFilters = {
        PNG_FILTER_NONE,
        PNG_FILTER_SUB,
        PNG_FILTER_UP,
        PNG_FILTER_AVG,
        PNG_FILTER_PAETH,
        PNG_ALL_FILTERS,
    };

    best_bytes->clear();
    std::vector<uint8_t> candidate;
    for (int mask : kFilters) {
        if (!encode_indexed_png_with_filter(size, pal.data(), static_cast<int>(pal.size()),
                                            rows.data(), mask, &candidate)) {
            return false;
        }
        if (best_bytes->empty() || candidate.size() < best_bytes->size()) {
            *best_bytes = candidate;
        }
    }
    return !best_bytes->empty();
}

bool write_file_bytes(const std::string& path, const std::vector<uint8_t>& bytes) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) {
        std::fprintf(stderr, "Failed to open %s\n", path.c_str());
        return false;
    }
    const bool ok = (std::fwrite(bytes.data(), 1, bytes.size(), fp) == bytes.size());
    std::fclose(fp);
    return ok;
}

bool render_icon(const MazdaEmblemSDF& sdf,
                 int size,
                 const std::string& out_path,
                 const std::string& mirror_path,
                 size_t* out_byte_len) {
    std::vector<Rgb8> pixels(static_cast<size_t>(size) * static_cast<size_t>(size));
    const int SS = 6; // 6x6 = 36 stratified supersamples per pixel
    const double inv_ss2 = 1.0 / (SS * SS);
    const double px_size = 2.0 / size;

    unsigned int nthreads = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> pool;

    auto worker = [&](unsigned int tid) {
        for (int py = static_cast<int>(tid); py < size; py += static_cast<int>(nthreads)) {
            for (int px = 0; px < size; ++px) {
                Vec3 acc{0.0, 0.0, 0.0};
                for (int sy = 0; sy < SS; ++sy) {
                    double fy = (py + (sy + 0.5) / SS) / size;
                    double y = 1.0 - 2.0 * fy; // Y-up in [-1, 1]
                    for (int sx = 0; sx < SS; ++sx) {
                        double fx = (px + (sx + 0.5) / SS) / size;
                        double x = 2.0 * fx - 1.0; // X-right in [-1, 1]
                        acc = acc + shade_pixel(sdf, x, y, px_size);
                    }
                }
                acc = acc * inv_ss2;
                const size_t idx =
                    static_cast<size_t>(py) * static_cast<size_t>(size) + static_cast<size_t>(px);
                pixels[idx] = {
                    static_cast<uint8_t>(std::lround(clampd(acc.x, 0.0, 1.0) * 255.0)),
                    static_cast<uint8_t>(std::lround(clampd(acc.y, 0.0, 1.0) * 255.0)),
                    static_cast<uint8_t>(std::lround(clampd(acc.z, 0.0, 1.0) * 255.0)),
                };
            }
        }
    };

    for (unsigned int t = 0; t < nthreads; ++t) pool.emplace_back(worker, t);
    for (auto& th : pool) th.join();

    QuantizedImage qimg = quantize_luma_palette(pixels, kPaletteSize);
    std::vector<uint8_t> png_bytes;
    if (!encode_best_indexed_png(size, qimg, &png_bytes)) {
        std::fprintf(stderr, "Failed to encode %dx%d indexed PNG\n", size, size);
        return false;
    }
    if (!write_file_bytes(out_path, png_bytes)) return false;
    if (!mirror_path.empty() && !write_file_bytes(mirror_path, png_bytes)) return false;

    *out_byte_len = png_bytes.size();
    std::printf("[MAZDA-ICON] Wrote %dx%d indexed PNG (PLTE=%zu, %.1f dB PSNR, %zu B): %s\n", size,
                size, qimg.palette.size(), qimg.psnr_db, png_bytes.size(), out_path.c_str());
    return true;
}

} // namespace

int main(int argc, char** argv) {
    std::string out_dir;
    std::string mirror_dir;
    std::string preview_256;

    for (int i = 1; i + 1 < argc; i += 2) {
        std::string a = argv[i];
        std::string v = argv[i + 1];
        if (a == "--out-dir") out_dir = v;
        else if (a == "--mirror-dir") mirror_dir = v;
        else if (a == "--preview-256") preview_256 = v;
    }
    if (out_dir.empty()) {
        std::fprintf(
            stderr,
            "Usage: %s --out-dir <dir> [--mirror-dir <dir>] [--preview-256 <png>]\n",
            argv[0]);
        return 1;
    }

    MazdaEmblemSDF sdf;
    size_t total_bytes = 0;
    for (int sz : {120, 180, 256}) {
        const std::string fname = "/carplay-mazda-oem-" + std::to_string(sz) + ".png";
        const std::string out_path = out_dir + fname;
        const std::string mirror_path = mirror_dir.empty() ? std::string() : (mirror_dir + fname);
        size_t len = 0;
        if (!render_icon(sdf, sz, out_path, mirror_path, &len)) return 1;
        total_bytes += len;
    }
    if (!preview_256.empty()) {
        size_t len = 0;
        if (!render_icon(sdf, 256, preview_256, std::string(), &len)) return 1;
    }
    std::printf("[MAZDA-ICON] Total 120+180+256 OEM PNG payload: %zu B\n", total_bytes);
    return 0;
}
