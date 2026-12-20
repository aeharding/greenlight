// SPDX-License-Identifier: GPL-3.0-or-later
// Greenlight OS — Shared Analytical Cubic-Bezier Mazda "Flying M" Emblem SDF
//
// Single source of truth shared between `mazda_icon.cpp` (CarPlay OEM return icons)
// and `mazda_crest_normal.cpp` (Sculpted Crest Boot Veil 3D normal & chamfer map).

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace greenlight_emblem {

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

inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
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
        // 1. Outer Sculpted Horizontal Shield-Oval (aspect ~1.25:1, spans x in [-0.728, +0.728], y in [-0.575, +0.575])
        {
            outer.add_cubic({0.000,  0.575}, { 0.375,  0.575}, { 0.688,  0.472}, { 0.728,  0.125});
            outer.add_cubic({0.728,  0.125}, { 0.748, -0.228}, { 0.460, -0.575}, { 0.000, -0.575});
            outer.add_cubic({0.000, -0.575}, {-0.460, -0.575}, {-0.748, -0.228}, {-0.728,  0.125});
            outer.add_cubic({-0.728, 0.125}, {-0.688,  0.472}, {-0.375,  0.575}, { 0.000,  0.575});
        }

        // 2. Upper Gull-Wing V-Bowl Cutout
        {
            top_hole.add_cubic({0.000,  0.482}, { 0.305,  0.482}, { 0.525,  0.422}, { 0.588,  0.308});
            top_hole.add_cubic({0.588,  0.308}, { 0.380,  0.345}, { 0.145,  0.195}, { 0.000, -0.078});
            top_hole.add_cubic({0.000, -0.078}, {-0.145,  0.195}, {-0.380,  0.345}, {-0.588,  0.308});
            top_hole.add_cubic({-0.588, 0.308}, {-0.525,  0.422}, {-0.305,  0.482}, { 0.000,  0.482});
        }

        // 3. Lower Continuous Horseshoe / Wing-Under Cutout
        {
            bot_hole.add_cubic({0.000, -0.285}, { 0.155,  0.030}, { 0.365,  0.220}, { 0.572,  0.188});
            bot_hole.add_cubic({0.572,  0.188}, { 0.625,  0.178}, { 0.630,  0.065}, { 0.618, -0.025});
            bot_hole.add_cubic({0.618, -0.025}, { 0.592, -0.268}, { 0.365, -0.476}, { 0.000, -0.476});
            bot_hole.add_cubic({0.000, -0.476}, {-0.365, -0.476}, {-0.592, -0.268}, {-0.618, -0.025});
            bot_hole.add_cubic({-0.618, -0.025}, {-0.630, 0.065}, {-0.625,  0.178}, {-0.572,  0.188});
            bot_hole.add_cubic({-0.572,  0.188}, {-0.365,  0.220}, {-0.155,  0.030}, { 0.000, -0.285});
        }
    }

    // Signed distance to the sculpted emblem: positive INSIDE metal, negative OUTSIDE.
    double eval(const Vec2& p) const {
        double d_out = outer.signed_distance(p);
        double d_top = top_hole.signed_distance(p);
        double d_bot = bot_hole.signed_distance(p);
        return std::min({d_out, -d_top, -d_bot});
    }

    // Sculpted 3D metallic bevel height field z(p) inside the emblem (used by mazda_icon).
    double height_profile(const Vec2& p) const {
        double d = eval(p);
        if (d <= 0.0) return 0.0;
        double bevel = smoothstep(0.0, 0.022, d) * 0.015;
        double ridge = std::pow(clampd(d / 0.068, 0.0, 1.0), 0.72) * 0.032;
        return bevel + ridge;
    }
};

} // namespace greenlight_emblem
