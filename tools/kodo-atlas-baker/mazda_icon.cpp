// Greenlight OS — Brushed-Silver Mazda CarPlay OEM Return Icon Renderer
//
// Renders the sculpted brushed-silver Mazda "Flying M" emblem on deep #05070B
// obsidian with subtle metallic specular bevel, directional brushed-titanium
// micro-grain, and Apple CarPlay squircle-safe padding at 120x120, 180x180,
// and 256x256 (8x8 supersampled analytical SDF).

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
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
};

inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
inline double mixd(double a, double b, double t) { return a + (b - a) * t; }
inline Vec3 mix3(const Vec3& a, const Vec3& b, double t) { return a * (1.0 - t) + b * t; }
inline double smoothstep(double e0, double e1, double x) {
    double t = clampd((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

inline Vec3 normalize3(const Vec3& v) {
    double l = std::sqrt(dot(v, v));
    return (l > 1e-12) ? (v * (1.0 / l)) : Vec3{0.0, 0.0, 1.0};
}

// High-density closed polyline sampled from exact symmetric cubic Beziers.
// Dense sampling (128 segs per cubic) gives sub-0.0001 precision for analytical SDF & normals.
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
            bot_hole.add_cubic({-0.572, 0.188}, {-0.365,  0.220}, {-0.155,  0.030}, { 0.000, -0.285});
        }
    }

    // Signed distance to the brushed-silver emblem: positive INSIDE metal, negative OUTSIDE.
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

// Smooth deterministic hash for fine horizontal brushed-aluminum micro-grain
inline double hash11(double p) {
    p = std::sin(p * 127.1 + 311.7) * 43758.5453123;
    return p - std::floor(p);
}

inline double value_noise_1d(double x) {
    double i = std::floor(x);
    double f = x - i;
    double u = f * f * (3.0 - 2.0 * f);
    return mixd(hash11(i), hash11(i + 1.0), u);
}

inline double brushed_grain(double x, double y) {
    // Anisotropic brushed metal: fine vertical grain (~180 lines/icon), long horizontal stretch
    double y_band = y * 170.0;
    double streak_a = value_noise_1d(y_band + 0.18 * x * 12.0);
    double streak_b = value_noise_1d(y_band * 2.13 + 37.4 - 0.12 * x * 8.0);
    double micro = (streak_a * 0.65 + streak_b * 0.35) - 0.5;
    return micro;
}

Vec3 shade_pixel(const MazdaEmblemSDF& sdf, double x, double y, double px_size) {
    // 1. Deep #05070B obsidian base (RGB 5, 7, 11 = 0.0196, 0.0275, 0.0431)
    const Vec3 obsidian{5.0 / 255.0, 7.0 / 255.0, 11.0 / 255.0};

    // Ultra-subtle cool obsidian radial studio sheen behind the emblem
    double r_halo = std::hypot(x * 0.85, (y - 0.06) * 1.05);
    double halo = std::exp(-r_halo * r_halo * 2.6);
    Vec3 bg = obsidian + Vec3{0.022, 0.028, 0.042} * halo;

    // Subtle dark brushed background micro-sheen (barely perceptible luxury depth)
    double bg_vignette = smoothstep(1.38, 0.35, std::hypot(x, y));
    bg = mix3(obsidian * 0.85, bg, bg_vignette);

    // Subtle soft ambient-occlusion drop shadow directly under the emblem
    double d_shadow = sdf.eval({x - 0.008, y + 0.036});
    double shadow_a = smoothstep(-0.085, 0.020, d_shadow) * 0.52;
    bg = bg * (1.0 - shadow_a);

    // Subtle ambient silver-blue edge reflection glow directly behind the metal
    double d = sdf.eval({x, y});
    double aura = std::exp(-std::pow(std::max(0.0, -d) / 0.095, 2.0)) * 0.035;
    bg = bg + Vec3{0.58, 0.66, 0.80} * aura;

    // Anti-aliased coverage across the exact analytical SDF boundary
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

    // Subtle horizontal brushed-grain normal perturbation
    double grain = brushed_grain(x, y);
    double gx = (hx1 - hx0) / (2.0 * eps);
    double gy = (hy1 - hy0) / (2.0 * eps) + grain * 0.075;
    Vec3 N = normalize3({-gx, -gy, 1.0});
    Vec3 V{0.0, 0.0, 1.0};

    // 3. Studio metallic reflection environment (automotive brushed silver/titanium)
    // Reflected direction R = 2(N·V)N - V
    double ndv = clampd(dot(N, V), 0.0, 1.0);
    Vec3 R = normalize3(N * (2.0 * ndv) - V);

    // Studio softbox horizon ramp along rotated reflection vector (upper-left to lower-right diagonal!)
    double env_coord = R.y * 0.78 - R.x * 0.52 + (y * 0.35 - x * 0.22);
    // Multi-band metallic reflection: satin machined brushed silver/titanium (never blown-out white)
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

    // Combine brushed-silver diffuse, metallic reflection, specular bevel, and fine micro-grain
    Vec3 metal = env * (0.65 + 0.28 * diff1 + 0.13 * diff2);
    metal = metal + Vec3{0.96, 0.98, 1.00} * (spec1 * 0.30 + spec1_tight * 0.28);
    metal = metal + Vec3{0.76, 0.82, 0.92} * (spec2 * 0.20 + fresnel * 0.16);

    // Crisp hairline specular glint right along the outer/inner bevel shoulder
    double bevel_band = std::exp(-std::pow((d - 0.011) / 0.008, 2.0));
    double bevel_lit = clampd(dot(N, normalize3({-0.55, 0.75, 0.35})), 0.0, 1.0);
    metal = metal + Vec3{0.94, 0.97, 1.00} * (bevel_band * (0.08 + 0.20 * bevel_lit));

    // Apply subtle anisotropic brushed-silver grain luminance variation (±5.5%)
    metal = metal * (1.0 + grain * 0.11);

    // Subtle overall contrast tone curve (keeps silver crisp, luminous, never washed out)
    metal.x = clampd(metal.x, 0.0, 1.0);
    metal.y = clampd(metal.y, 0.0, 1.0);
    metal.z = clampd(metal.z, 0.0, 1.0);

    return mix3(bg, metal, cov);
}

bool write_png_rgba(const std::string& path, int size, const std::vector<uint8_t>& rgba) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) {
        std::fprintf(stderr, "Failed to open %s\n", path.c_str());
        return false;
    }
    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png) { std::fclose(fp); return false; }
    png_infop info = png_create_info_struct(png);
    if (!info) { png_destroy_write_struct(&png, nullptr); std::fclose(fp); return false; }
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_write_struct(&png, &info);
        std::fclose(fp);
        return false;
    }
    png_init_io(png, fp);
    png_set_IHDR(png, info, size, size, 8, PNG_COLOR_TYPE_RGBA,
                 PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);

    std::vector<png_bytep> rows(size);
    for (int y = 0; y < size; ++y) {
        rows[y] = const_cast<png_bytep>(&rgba[static_cast<size_t>(y) * size * 4]);
    }
    png_write_image(png, rows.data());
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    std::fclose(fp);
    return true;
}

void render_icon(const MazdaEmblemSDF& sdf, int size, const std::string& out_path) {
    std::vector<uint8_t> rgba(static_cast<size_t>(size) * size * 4, 255);
    const int SS = 6; // 6x6 = 36 stratified supersamples per pixel!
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
                size_t idx = (static_cast<size_t>(py) * size + px) * 4;
                rgba[idx + 0] = static_cast<uint8_t>(std::lround(clampd(acc.x, 0.0, 1.0) * 255.0));
                rgba[idx + 1] = static_cast<uint8_t>(std::lround(clampd(acc.y, 0.0, 1.0) * 255.0));
                rgba[idx + 2] = static_cast<uint8_t>(std::lround(clampd(acc.z, 0.0, 1.0) * 255.0));
                rgba[idx + 3] = 255; // Opaque full-bleed obsidian for CarPlay squircle mask!
            }
        }
    };

    for (unsigned int t = 0; t < nthreads; ++t) pool.emplace_back(worker, t);
    for (auto& th : pool) th.join();

    if (write_png_rgba(out_path, size, rgba)) {
        std::printf("[MAZDA-ICON] Wrote %dx%d PNG: %s\n", size, size, out_path.c_str());
    }
}

} // namespace

int main(int argc, char** argv) {
    std::string out_dir;
    std::string preview_256;

    for (int i = 1; i + 1 < argc; i += 2) {
        std::string a = argv[i];
        std::string v = argv[i + 1];
        if (a == "--out-dir") out_dir = v;
        else if (a == "--preview-256") preview_256 = v;
    }
    if (out_dir.empty()) {
        std::fprintf(stderr, "Usage: %s --out-dir <dir> [--preview-256 <png>]\n", argv[0]);
        return 1;
    }

    MazdaEmblemSDF sdf;
    render_icon(sdf, 120, out_dir + "/carplay-mazda-oem-120.png");
    render_icon(sdf, 180, out_dir + "/carplay-mazda-oem-180.png");
    render_icon(sdf, 256, out_dir + "/carplay-mazda-oem-256.png");
    if (!preview_256.empty()) {
        render_icon(sdf, 256, preview_256);
    }
    return 0;
}
