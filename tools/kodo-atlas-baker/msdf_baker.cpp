// Greenlight OS — Kodo Obsidian v1.3 Offline MSDF Font Atlas Baker
//
// Generates a genuine 3-channel RGB8 Multi-Channel Signed Distance Field (MSDF)
// atlas for Inter Regular (400), Medium (500), and Semibold (600) from
// `Inter-Regular.ttf` via:
//   1. Exact planar non-zero winding union (resolving Inter v4's self-intersecting
//      and overlapping contours cleanly without losing quadratic Bezier precision).
//   2. Chlumsky corner-preserving RGB edge coloring (Cyan/Magenta/Yellow secondary
//      colors) + analytical line & quadratic Bezier signed distance + pseudo-distance.
//   3. Metric-preserving analytical signed-distance optical dilation for 500 & 600
//      (anchoring baseline y=0 and cap-height while thickening stems & preserving
//      razor-sharp corners via MSDF pseudo-distance offset).
//   4. Bilinear-midpoint MSDF error correction eliminating channel-clash speckles.
//   5. Native OpenType tabular numerals (`zero.tf..nine.tf`) with uniform advance per weight.
//   6. Clean synthesized geometric vector outlines for Kodo UI symbols missing from TTF.
//   7. Exact CPU GLSL ES 1.00 MSDF reconstruction specimen PNG + FreeType ground-truth check.

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H
#include FT_TRUETYPE_TABLES_H

#include <png.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }
};

inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline double length_sq(const Vec2& v) { return v.x * v.x + v.y * v.y; }
inline double length(const Vec2& v) { return std::sqrt(length_sq(v)); }

inline Vec2 normalize_or(const Vec2& v, const Vec2& fallback = {1.0, 0.0}) {
    double l = length(v);
    if (l > 1e-12) return {v.x / l, v.y / l};
    return fallback;
}

inline double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

inline double median3(double a, double b, double c) {
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

struct BBox {
    double min_x = 1e30, min_y = 1e30;
    double max_x = -1e30, max_y = -1e30;

    void expand(const Vec2& p) {
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
    }
    void expand(const BBox& b) {
        if (b.valid()) {
            min_x = std::min(min_x, b.min_x);
            min_y = std::min(min_y, b.min_y);
            max_x = std::max(max_x, b.max_x);
            max_y = std::max(max_y, b.max_y);
        }
    }
    bool valid() const { return max_x >= min_x && max_y >= min_y; }
    bool overlaps(const BBox& o, double pad = 0.0) const {
        return !(max_x + pad < o.min_x || o.max_x + pad < min_x ||
                 max_y + pad < o.min_y || o.max_y + pad < min_y);
    }
    double diag() const {
        return std::hypot(max_x - min_x, max_y - min_y);
    }
};

// Edge color bitmask
enum EdgeColor : uint8_t {
    COLOR_BLACK   = 0,
    COLOR_RED     = 1,
    COLOR_GREEN   = 2,
    COLOR_YELLOW  = 3, // R | G
    COLOR_BLUE    = 4,
    COLOR_MAGENTA = 5, // R | B
    COLOR_CYAN    = 6, // G | B
    COLOR_WHITE   = 7, // R | G | B
};

struct SignedDistance {
    double dist = -1e30;
    double ortho = 0.0; // |cross(unit_dir, unit_vec)| (higher = more orthogonal)

    // True if `this` is strictly closer than `o`
    bool closer_than(const SignedDistance& o) const {
        double da = std::fabs(dist);
        double db = std::fabs(o.dist);
        if (std::fabs(da - db) > 1e-12) return da < db;
        return ortho > o.ortho;
    }
};

// Solve a*x^2 + b*x + c = 0; returns number of real roots in out[0..1]
int solve_quadratic(double a, double b, double c, double out[2]) {
    if (std::fabs(a) < 1e-14) {
        if (std::fabs(b) < 1e-14) return 0;
        out[0] = -c / b;
        return 1;
    }
    double d = b * b - 4.0 * a * c;
    if (d < -1e-14) return 0;
    if (d <= 0.0) {
        out[0] = -b / (2.0 * a);
        return 1;
    }
    double sd = std::sqrt(d);
    // Numerically stable quadratic roots
    double q = -0.5 * (b + (b >= 0.0 ? sd : -sd));
    if (std::fabs(q) < 1e-15) {
        out[0] = (-b + sd) / (2.0 * a);
        out[1] = (-b - sd) / (2.0 * a);
    } else {
        out[0] = q / a;
        out[1] = c / q;
    }
    return 2;
}

// Solve a*x^3 + b*x^2 + c*x + d = 0; returns number of real roots in out[0..2]
int solve_cubic(double a, double b, double c, double d, double out[3]) {
    if (std::fabs(a) < 1e-14) {
        return solve_quadratic(b, c, d, out);
    }
    double bn = b / a;
    double cn = c / a;
    double dn = d / a;

    double q = (bn * bn - 3.0 * cn) / 9.0;
    double r = (2.0 * bn * bn * bn - 9.0 * bn * cn + 27.0 * dn) / 54.0;
    double q3 = q * q * q;
    double r2 = r * r;
    double b3 = bn / 3.0;

    if (r2 < q3) {
        double ratio = clampd(r / std::sqrt(q3), -1.0, 1.0);
        double t = std::acos(ratio);
        double s = -2.0 * std::sqrt(q);
        out[0] = s * std::cos(t / 3.0) - b3;
        out[1] = s * std::cos((t + 2.0 * PI) / 3.0) - b3;
        out[2] = s * std::cos((t - 2.0 * PI) / 3.0) - b3;
        return 3;
    } else {
        double A = -std::cbrt(std::fabs(r) + std::sqrt(std::max(0.0, r2 - q3)));
        if (r < 0.0) A = -A;
        double B = (std::fabs(A) > 1e-15) ? (q / A) : 0.0;
        out[0] = (A + B) - b3;
        if (std::fabs(A - B) < 1e-12 && std::fabs(A) > 1e-15) {
            out[1] = -0.5 * (A + B) - b3;
            return 2;
        }
        return 1;
    }
}

struct Edge {
    bool is_quad = false;
    Vec2 p0, p1, p2; // For line: p0 -> p2 (p1 = midpoint). For quad: p0 -> p1 (ctrl) -> p2.
    uint8_t color = COLOR_WHITE;

    static Edge make_line(const Vec2& a, const Vec2& b, uint8_t col = COLOR_WHITE) {
        Edge e;
        e.is_quad = false;
        e.p0 = a;
        e.p1 = (a + b) * 0.5;
        e.p2 = b;
        e.color = col;
        return e;
    }

    static Edge make_quad(const Vec2& a, const Vec2& c, const Vec2& b, uint8_t col = COLOR_WHITE) {
        Edge e;
        // Demote collinear/nearly-linear quad to exact line
        Vec2 ab = b - a;
        double ab_len = length(ab);
        if (ab_len > 1e-12) {
            double h = std::fabs(cross(ab, c - a)) / ab_len;
            double proj = dot(c - a, ab) / (ab_len * ab_len);
            if (h < 1e-7 && proj >= -1e-6 && proj <= 1.0 + 1e-6) {
                return make_line(a, b, col);
            }
        }
        e.is_quad = true;
        e.p0 = a;
        e.p1 = c;
        e.p2 = b;
        e.color = col;
        return e;
    }

    Vec2 eval(double t) const {
        if (!is_quad) {
            return p0 * (1.0 - t) + p2 * t;
        }
        double u = 1.0 - t;
        return p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
    }

    Vec2 deriv(double t) const {
        if (!is_quad) {
            return p2 - p0;
        }
        Vec2 d = (p1 - p0) * (2.0 * (1.0 - t)) + (p2 - p1) * (2.0 * t);
        if (length_sq(d) < 1e-18) {
            // Degenerate control point coincident with endpoint
            return p2 - p0;
        }
        return d;
    }

    double approx_length() const {
        if (!is_quad) return length(p2 - p0);
        return 0.5 * (length(p2 - p0) + length(p1 - p0) + length(p2 - p1));
    }

    BBox bbox() const {
        BBox b;
        b.expand(p0);
        b.expand(p2);
        if (is_quad) {
            // Exact quadratic bbox (check extrema)
            double denom_x = p0.x - 2.0 * p1.x + p2.x;
            if (std::fabs(denom_x) > 1e-14) {
                double tx = (p0.x - p1.x) / denom_x;
                if (tx > 0.0 && tx < 1.0) b.expand(eval(tx));
            }
            double denom_y = p0.y - 2.0 * p1.y + p2.y;
            if (std::fabs(denom_y) > 1e-14) {
                double ty = (p0.y - p1.y) / denom_y;
                if (ty > 0.0 && ty < 1.0) b.expand(eval(ty));
            }
        }
        return b;
    }

    BBox ctrl_bbox() const {
        BBox b;
        b.expand(p0);
        b.expand(p2);
        if (is_quad) b.expand(p1);
        return b;
    }

    Edge reversed() const {
        Edge e = *this;
        std::swap(e.p0, e.p2);
        return e;
    }

    std::pair<Edge, Edge> split(double t) const {
        if (!is_quad) {
            Vec2 m = eval(t);
            return {make_line(p0, m, color), make_line(m, p2, color)};
        }
        Vec2 q0 = p0 * (1.0 - t) + p1 * t;
        Vec2 q1 = p1 * (1.0 - t) + p2 * t;
        Vec2 r = q0 * (1.0 - t) + q1 * t;
        return {make_quad(p0, q0, r, color), make_quad(r, q1, p2, color)};
    }

    Edge subsegment(double t0, double t1) const {
        if (t0 <= 0.0 && t1 >= 1.0) return *this;
        if (!is_quad) {
            return make_line(eval(t0), eval(t1), color);
        }
        Edge a = split(t1).first;
        double rel = (t1 > 1e-14) ? (t0 / t1) : 0.0;
        return a.split(rel).second;
    }

    // Exact signed distance (filled interior is strictly on the RIGHT of directed edge:
    // cross(T, P - Q) < 0 => INSIDE => POSITIVE distance).
    SignedDistance signed_distance(const Vec2& p, double& out_t) const {
        if (!is_quad) {
            Vec2 aq = p - p0;
            Vec2 ab = p2 - p0;
            double ab_sq = length_sq(ab);
            double t = (ab_sq > 1e-18) ? (dot(aq, ab) / ab_sq) : 0.0;
            double t_clamped = clampd(t, 0.0, 1.0);
            out_t = t_clamped;
            Vec2 q = p0 + ab * t_clamped;
            Vec2 v = p - q;
            double d = length(v);
            double s = (cross(ab, v) < 0.0) ? 1.0 : -1.0;
            double ortho = (d > 1e-14 && ab_sq > 1e-18)
                               ? std::fabs(cross(ab, v)) / (std::sqrt(ab_sq) * d)
                               : 0.0;
            return {s * d, ortho};
        }

        // Quadratic Bezier: B(t) - P = qa + 2*ab*t + br*t^2
        Vec2 qa = p0 - p;
        Vec2 ab = p1 - p0;
        Vec2 br = p2 - p1 * 2.0 + p0;

        double a = dot(br, br);
        double b = 3.0 * dot(ab, br);
        double c = 2.0 * dot(ab, ab) + dot(qa, br);
        double d = dot(qa, ab);

        double roots[3];
        int nroots = solve_cubic(a, b, c, d, roots);

        // Always evaluate endpoints t = 0 and t = 1
        auto eval_cand = [&](double t) -> SignedDistance {
            Vec2 q = eval(t);
            Vec2 v = p - q;
            Vec2 T = deriv(t);
            double dist = length(v);
            double tl = length(T);
            double s = (cross(T, v) < 0.0) ? 1.0 : -1.0;
            double ortho = (dist > 1e-14 && tl > 1e-14)
                               ? std::fabs(cross(T, v)) / (tl * dist)
                               : 0.0;
            return {s * dist, ortho};
        };

        SignedDistance best = eval_cand(0.0);
        out_t = 0.0;

        SignedDistance sd1 = eval_cand(1.0);
        if (sd1.closer_than(best)) {
            best = sd1;
            out_t = 1.0;
        }

        for (int i = 0; i < nroots; ++i) {
            double t = roots[i];
            if (t > 0.0 && t < 1.0) {
                SignedDistance sd = eval_cand(t);
                if (sd.closer_than(best)) {
                    best = sd;
                    out_t = t;
                }
            }
        }
        return best;
    }

    // Convert true signed distance to Chlumsky pseudo-distance beyond endpoints.
    double pseudo_distance(const Vec2& p, const SignedDistance& sd, double t) const {
        if (t <= 0.0) {
            Vec2 dir = normalize_or(deriv(0.0));
            Vec2 aq = p - p0;
            double ts = dot(aq, dir);
            if (ts < 0.0) {
                double perp = -cross(dir, aq);
                if (std::fabs(perp) <= std::fabs(sd.dist)) {
                    return perp;
                }
            }
        } else if (t >= 1.0) {
            Vec2 dir = normalize_or(deriv(1.0));
            Vec2 bq = p - p2;
            double ts = dot(bq, dir);
            if (ts > 0.0) {
                double perp = -cross(dir, bq);
                if (std::fabs(perp) <= std::fabs(sd.dist)) {
                    return perp;
                }
            }
        }
        return sd.dist;
    }
};

struct Contour {
    std::vector<Edge> edges;
};

struct Shape {
    std::vector<Contour> contours;

    BBox bbox() const {
        BBox b;
        for (const auto& c : contours) {
            for (const auto& e : c.edges) {
                b.expand(e.bbox());
            }
        }
        return b;
    }
};

// ============================================================================
// Exact Planar Non-Zero Winding Union
// ============================================================================

struct MonoEdge {
    bool is_quad;
    Vec2 p0, p1, p2;
    double y_min, y_max;
};

std::vector<MonoEdge> build_y_monotonic(const Shape& shape) {
    std::vector<MonoEdge> out;
    auto push_e = [&](const Edge& e) {
        MonoEdge m;
        m.is_quad = e.is_quad;
        m.p0 = e.p0;
        m.p1 = e.p1;
        m.p2 = e.p2;
        m.y_min = std::min(e.p0.y, e.p2.y);
        m.y_max = std::max(e.p0.y, e.p2.y);
        if (m.y_max - m.y_min > 1e-13) out.push_back(m);
    };
    for (const auto& c : shape.contours) {
        for (const auto& e : c.edges) {
            if (!e.is_quad) {
                push_e(e);
            } else {
                double denom = e.p0.y - 2.0 * e.p1.y + e.p2.y;
                if (std::fabs(denom) > 1e-14) {
                    double ty = (e.p0.y - e.p1.y) / denom;
                    if (ty > 1e-9 && ty < 1.0 - 1e-9) {
                        auto sp = e.split(ty);
                        push_e(sp.first);
                        push_e(sp.second);
                        continue;
                    }
                }
                push_e(e);
            }
        }
    }
    return out;
}

int compute_winding(const std::vector<MonoEdge>& edges, const Vec2& p) {
    int winding = 0;
    for (const auto& e : edges) {
        if (p.y < e.y_min || p.y >= e.y_max) continue;
        bool up = (e.p0.y <= p.y && e.p2.y > p.y);
        bool down = (e.p2.y <= p.y && e.p0.y > p.y);
        if (!up && !down) continue;

        double x_cross = 0.0;
        if (!e.is_quad) {
            double t = (p.y - e.p0.y) / (e.p2.y - e.p0.y);
            x_cross = e.p0.x + t * (e.p2.x - e.p0.x);
        } else {
            // Monotonic quadratic: exact unique root in [0, 1]
            double a = e.p0.y - 2.0 * e.p1.y + e.p2.y;
            double b = 2.0 * (e.p1.y - e.p0.y);
            double c = e.p0.y - p.y;
            double roots[2];
            int nr = solve_quadratic(a, b, c, roots);
            double best_t = 0.5;
            double best_err = 1e30;
            for (int i = 0; i < nr; ++i) {
                if (roots[i] >= -1e-7 && roots[i] <= 1.0 + 1e-7) {
                    double t = clampd(roots[i], 0.0, 1.0);
                    double u = 1.0 - t;
                    double yv = u * u * e.p0.y + 2.0 * u * t * e.p1.y + t * t * e.p2.y;
                    double err = std::fabs(yv - p.y);
                    if (err < best_err) {
                        best_err = err;
                        best_t = t;
                    }
                }
            }
            double u = 1.0 - best_t;
            x_cross = u * u * e.p0.x + 2.0 * u * best_t * e.p1.x + best_t * best_t * e.p2.x;
        }
        if (x_cross > p.x) {
            winding += up ? 1 : -1;
        }
    }
    return winding;
}

void intersect_line_line(
    const Edge& a, const Edge& b,
    std::vector<double>& ta, std::vector<double>& tb)
{
    Vec2 da = a.p2 - a.p0;
    Vec2 db = b.p2 - b.p0;
    double denom = cross(da, db);
    Vec2 diff = b.p0 - a.p0;

    if (std::fabs(denom) > 1e-11) {
        double ua = cross(diff, db) / denom;
        double ub = cross(diff, da) / denom;
        if (ua >= -1e-6 && ua <= 1.0 + 1e-6 && ub >= -1e-6 && ub <= 1.0 + 1e-6) {
            if (ua > 1e-5 && ua < 1.0 - 1e-5) ta.push_back(ua);
            if (ub > 1e-5 && ub < 1.0 - 1e-5) tb.push_back(ub);
        }
    } else {
        // Check collinearity & overlapping endpoints
        double la = length(da);
        double lb = length(db);
        if (la > 1e-10 && lb > 1e-10) {
            double perp = std::fabs(cross(da, diff)) / la;
            if (perp < 1e-5) {
                double t0 = dot(b.p0 - a.p0, da) / (la * la);
                double t1 = dot(b.p2 - a.p0, da) / (la * la);
                if (t0 > 1e-5 && t0 < 1.0 - 1e-5) ta.push_back(t0);
                if (t1 > 1e-5 && t1 < 1.0 - 1e-5) ta.push_back(t1);
                double u0 = dot(a.p0 - b.p0, db) / (lb * lb);
                double u1 = dot(a.p2 - b.p0, db) / (lb * lb);
                if (u0 > 1e-5 && u0 < 1.0 - 1e-5) tb.push_back(u0);
                if (u1 > 1e-5 && u1 < 1.0 - 1e-5) tb.push_back(u1);
            }
        }
    }
}

void intersect_line_quad(
    const Edge& line, const Edge& quad,
    std::vector<double>& tl, std::vector<double>& tq)
{
    Vec2 dl = line.p2 - line.p0;
    double len = length(dl);
    if (len < 1e-12) return;
    Vec2 ux = dl / len;
    Vec2 uy = {-ux.y, ux.x};

    auto to_local = [&](const Vec2& p) -> Vec2 {
        Vec2 d = p - line.p0;
        return {dot(d, ux), dot(d, uy)};
    };
    Vec2 q0 = to_local(quad.p0);
    Vec2 q1 = to_local(quad.p1);
    Vec2 q2 = to_local(quad.p2);

    // Solve y(t) = (q0.y - 2*q1.y + q2.y)*t^2 + 2*(q1.y - q0.y)*t + q0.y = 0
    double A = q0.y - 2.0 * q1.y + q2.y;
    double B = 2.0 * (q1.y - q0.y);
    double C = q0.y;
    double roots[2];
    int nr = solve_quadratic(A, B, C, roots);
    for (int i = 0; i < nr; ++i) {
        double t = roots[i];
        if (t >= -1e-6 && t <= 1.0 + 1e-6) {
            double tc = clampd(t, 0.0, 1.0);
            double u = 1.0 - tc;
            double x = u * u * q0.x + 2.0 * u * tc * q1.x + tc * tc * q2.x;
            double ul = x / len;
            if (ul >= -1e-6 && ul <= 1.0 + 1e-6) {
                if (ul > 1e-5 && ul < 1.0 - 1e-5) tl.push_back(ul);
                if (tc > 1e-5 && tc < 1.0 - 1e-5) tq.push_back(tc);
            }
        }
    }
}

void intersect_quad_quad_rec(
    const Edge& a, double a0, double a1,
    const Edge& b, double b0, double b1,
    int depth,
    std::vector<double>& ta, std::vector<double>& tb)
{
    BBox ba = a.ctrl_bbox();
    BBox bb = b.ctrl_bbox();
    if (!ba.overlaps(bb, 1e-7)) return;

    double da = ba.diag();
    double db = bb.diag();
    if ((da < 1e-6 && db < 1e-6) || depth >= 26) {
        // Approximate both tiny arcs by chords and intersect analytically
        Vec2 va = a.p2 - a.p0;
        Vec2 vb = b.p2 - b.p0;
        double denom = cross(va, vb);
        if (std::fabs(denom) > 1e-15) {
            Vec2 diff = b.p0 - a.p0;
            double ua = cross(diff, vb) / denom;
            double ub = cross(diff, va) / denom;
            if (ua >= -0.05 && ua <= 1.05 && ub >= -0.05 && ub <= 1.05) {
                double fa = a0 + clampd(ua, 0.0, 1.0) * (a1 - a0);
                double fb = b0 + clampd(ub, 0.0, 1.0) * (b1 - b0);
                if (fa > 1e-5 && fa < 1.0 - 1e-5) ta.push_back(fa);
                if (fb > 1e-5 && fb < 1.0 - 1e-5) tb.push_back(fb);
            }
        } else {
            double fa = 0.5 * (a0 + a1);
            double fb = 0.5 * (b0 + b1);
            if (length(a.eval(0.5) - b.eval(0.5)) < 1e-5) {
                if (fa > 1e-5 && fa < 1.0 - 1e-5) ta.push_back(fa);
                if (fb > 1e-5 && fb < 1.0 - 1e-5) tb.push_back(fb);
            }
        }
        return;
    }

    if (da >= db) {
        auto sp = a.split(0.5);
        double am = 0.5 * (a0 + a1);
        intersect_quad_quad_rec(sp.first, a0, am, b, b0, b1, depth + 1, ta, tb);
        intersect_quad_quad_rec(sp.second, am, a1, b, b0, b1, depth + 1, ta, tb);
    } else {
        auto sp = b.split(0.5);
        double bm = 0.5 * (b0 + b1);
        intersect_quad_quad_rec(a, a0, a1, sp.first, b0, bm, depth + 1, ta, tb);
        intersect_quad_quad_rec(a, a0, a1, sp.second, bm, b1, depth + 1, ta, tb);
    }
}

void check_endpoint_on_edge(const Vec2& pt, const Edge& e, std::vector<double>& te) {
    double t = 0.0;
    SignedDistance sd = e.signed_distance(pt, t);
    if (std::fabs(sd.dist) < 2e-5 && t > 1e-5 && t < 1.0 - 1e-5) {
        te.push_back(t);
    }
}

Shape resolve_non_zero_winding(const Shape& raw, const std::string& debug_label) {
    // 1. Flatten all edges
    std::vector<Edge> all_edges;
    for (const auto& c : raw.contours) {
        for (const auto& e : c.edges) {
            if (e.approx_length() > 1e-6) {
                all_edges.push_back(e);
            }
        }
    }
    if (all_edges.empty()) return {};

    size_t n = all_edges.size();
    std::vector<BBox> bboxes(n);
    for (size_t i = 0; i < n; ++i) bboxes[i] = all_edges[i].bbox();

    std::vector<std::vector<double>> splits(n);

    // 2. Pairwise intersections + endpoint-on-interior checks
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            if (!bboxes[i].overlaps(bboxes[j], 3e-5)) continue;
            const Edge& ei = all_edges[i];
            const Edge& ej = all_edges[j];
            if (!ei.is_quad && !ej.is_quad) {
                intersect_line_line(ei, ej, splits[i], splits[j]);
            } else if (!ei.is_quad && ej.is_quad) {
                intersect_line_quad(ei, ej, splits[i], splits[j]);
            } else if (ei.is_quad && !ej.is_quad) {
                intersect_line_quad(ej, ei, splits[j], splits[i]);
            } else {
                intersect_quad_quad_rec(ei, 0.0, 1.0, ej, 0.0, 1.0, 0, splits[i], splits[j]);
            }
            check_endpoint_on_edge(ei.p0, ej, splits[j]);
            check_endpoint_on_edge(ei.p2, ej, splits[j]);
            check_endpoint_on_edge(ej.p0, ei, splits[i]);
            check_endpoint_on_edge(ej.p2, ei, splits[i]);
        }
    }

    // 3. Split all edges at sorted unique parameters
    std::vector<Edge> pieces;
    pieces.reserve(n * 2);
    for (size_t i = 0; i < n; ++i) {
        auto& sp = splits[i];
        std::sort(sp.begin(), sp.end());
        std::vector<double> uniq;
        for (double t : sp) {
            if (t <= 1e-5 || t >= 1.0 - 1e-5) continue;
            if (uniq.empty() || t - uniq.back() > 1e-5) uniq.push_back(t);
        }
        if (uniq.empty()) {
            pieces.push_back(all_edges[i]);
        } else {
            double prev = 0.0;
            for (double t : uniq) {
                Edge sub = all_edges[i].subsegment(prev, t);
                if (sub.approx_length() > 1e-5) pieces.push_back(sub);
                prev = t;
            }
            Edge tail = all_edges[i].subsegment(prev, 1.0);
            if (tail.approx_length() > 1e-5) pieces.push_back(tail);
        }
    }

    // 4. Deduplicate coincident sub-edges (same or reversed)
    std::vector<Edge> dedup;
    dedup.reserve(pieces.size());
    for (const auto& e : pieces) {
        Vec2 m = e.eval(0.5);
        bool dup = false;
        for (const auto& k : dedup) {
            Vec2 km = k.eval(0.5);
            if (length(m - km) > 3e-5) continue;
            bool same = (length(e.p0 - k.p0) < 3e-5 && length(e.p2 - k.p2) < 3e-5);
            bool rev  = (length(e.p0 - k.p2) < 3e-5 && length(e.p2 - k.p0) < 3e-5);
            if (same || rev) {
                dup = true;
                break;
            }
        }
        if (!dup) dedup.push_back(e);
    }

    // 5. Filter & orient true boundary edges using exact non-zero winding of original shape
    std::vector<MonoEdge> mono = build_y_monotonic(raw);
    std::vector<BBox> dedup_bb(dedup.size());
    for (size_t i = 0; i < dedup.size(); ++i) dedup_bb[i] = dedup[i].bbox();

    std::vector<Edge> boundary;
    boundary.reserve(dedup.size());

    for (size_t i = 0; i < dedup.size(); ++i) {
        const Edge& e = dedup[i];
        Vec2 M = e.eval(0.5);
        Vec2 T = normalize_or(e.deriv(0.5));
        Vec2 NL = {-T.y, T.x};
        Vec2 NR = {T.y, -T.x};

        // Find distance to nearest OTHER piece so eps never jumps across a thin wall
        double min_other = 1.0;
        for (size_t j = 0; j < dedup.size(); ++j) {
            if (j == i) continue;
            // Quick bbox check
            const BBox& bj = dedup_bb[j];
            double dx = std::max({0.0, bj.min_x - M.x, M.x - bj.max_x});
            double dy = std::max({0.0, bj.min_y - M.y, M.y - bj.max_y});
            if (dx * dx + dy * dy >= min_other * min_other) continue;
            double dummy_t = 0.0;
            SignedDistance sd = dedup[j].signed_distance(M, dummy_t);
            double ad = std::fabs(sd.dist);
            if (ad > 1e-8 && ad < min_other) min_other = ad;
        }
        double eps = clampd(0.25 * min_other, 1e-6, 1e-3);

        bool inL = (compute_winding(mono, M + NL * eps) != 0);
        bool inR = (compute_winding(mono, M + NR * eps) != 0);

        if (inL == inR) continue; // Interior overlap edge or empty sliver -> discard!
        if (inR && !inL) {
            boundary.push_back(e);
        } else {
            boundary.push_back(e.reversed());
        }
    }

    if (boundary.empty()) return {};

    // 6. Snap vertices & chain surviving directed edges into clean closed contours
    struct Vertex {
        Vec2 pos;
        std::vector<size_t> out_edges;
    };
    std::vector<Vertex> verts;
    auto get_vert = [&](const Vec2& p) -> size_t {
        for (size_t i = 0; i < verts.size(); ++i) {
            if (length(verts[i].pos - p) < 2e-4) return i;
        }
        verts.push_back({p, {}});
        return verts.size() - 1;
    };

    std::vector<std::pair<size_t, size_t>> edge_verts(boundary.size());
    for (size_t i = 0; i < boundary.size(); ++i) {
        size_t u = get_vert(boundary[i].p0);
        size_t v = get_vert(boundary[i].p2);
        boundary[i].p0 = verts[u].pos;
        boundary[i].p2 = verts[v].pos;
        edge_verts[i] = {u, v};
        verts[u].out_edges.push_back(i);
    }

    std::vector<bool> used(boundary.size(), false);
    Shape result;

    for (size_t start_e = 0; start_e < boundary.size(); ++start_e) {
        if (used[start_e]) continue;
        Contour contour;
        size_t cur_e = start_e;
        size_t start_v = edge_verts[start_e].first;

        while (true) {
            used[cur_e] = true;
            contour.edges.push_back(boundary[cur_e]);
            size_t cur_v = edge_verts[cur_e].second;
            if (cur_v == start_v) break;

            // Incoming direction at cur_v
            Vec2 in_dir = normalize_or(boundary[cur_e].deriv(1.0));
            // Reverse incoming vector (pointing back along incoming edge)
            Vec2 back = {-in_dir.x, -in_dir.y};
            double back_ang = std::atan2(back.y, back.x);

            // Pick unused outgoing edge with smallest positive CCW angle from `back`
            // (sharpest right-hand turn, hugging the filled right side!)
            size_t best_next = std::numeric_limits<size_t>::max();
            double best_ang = 1e30;
            for (size_t cand : verts[cur_v].out_edges) {
                if (used[cand]) continue;
                Vec2 out_dir = normalize_or(boundary[cand].deriv(0.0));
                double ang = std::atan2(out_dir.y, out_dir.x) - back_ang;
                while (ang <= 1e-9) ang += 2.0 * PI;
                while (ang > 2.0 * PI + 1e-9) ang -= 2.0 * PI;
                if (ang < best_ang) {
                    best_ang = ang;
                    best_next = cand;
                }
            }
            if (best_next == std::numeric_limits<size_t>::max()) {
                std::fprintf(stderr, "[warn] open contour chain in glyph %s\n", debug_label.c_str());
                break;
            }
            cur_e = best_next;
        }
        if (!contour.edges.empty()) {
            result.contours.push_back(std::move(contour));
        }
    }

    // 7. Merge collinear adjacent line segments inside each contour
    for (auto& c : result.contours) {
        bool merged = true;
        while (merged && c.edges.size() >= 2) {
            merged = false;
            for (size_t i = 0; i < c.edges.size(); ++i) {
                size_t j = (i + 1) % c.edges.size();
                if (!c.edges[i].is_quad && !c.edges[j].is_quad) {
                    Vec2 d1 = normalize_or(c.edges[i].p2 - c.edges[i].p0);
                    Vec2 d2 = normalize_or(c.edges[j].p2 - c.edges[j].p0);
                    if (dot(d1, d2) > 0.99999 && std::fabs(cross(d1, d2)) < 1e-4) {
                        c.edges[i] = Edge::make_line(c.edges[i].p0, c.edges[j].p2);
                        c.edges.erase(c.edges.begin() + j);
                        merged = true;
                        break;
                    }
                }
            }
        }
    }

    return result;
}

// ============================================================================
// Chlumsky Corner-Preserving 3-Channel Edge Coloring
// ============================================================================

inline bool is_corner(const Vec2& a_dir, const Vec2& b_dir, double cross_threshold) {
    return dot(a_dir, b_dir) <= 0.0 || std::fabs(cross(a_dir, b_dir)) > cross_threshold;
}

void color_edges_simple(Shape& shape, double angle_threshold = 3.0) {
    double cross_threshold = std::sin(angle_threshold);
    // Secondary colors: Cyan (G|B), Magenta (R|B), Yellow (R|G)
    constexpr uint8_t palette[3] = {COLOR_CYAN, COLOR_MAGENTA, COLOR_YELLOW};

    for (auto& c : shape.contours) {
        size_t m = c.edges.size();
        if (m == 0) continue;

        std::vector<size_t> corners;
        for (size_t i = 0; i < m; ++i) {
            const Edge& prev = c.edges[(i + m - 1) % m];
            const Edge& curr = c.edges[i];
            Vec2 d_prev = normalize_or(prev.deriv(1.0));
            Vec2 d_curr = normalize_or(curr.deriv(0.0));
            if (is_corner(d_prev, d_curr, cross_threshold)) {
                corners.push_back(i);
            }
        }

        if (corners.empty()) {
            // Smooth closed loop (e.g. O, o, 0, dot, degree) -> White (all 3 channels)
            for (auto& e : c.edges) e.color = COLOR_WHITE;
        } else if (corners.size() == 1) {
            // Teardrop contour (1 corner): rotate corner to 0 and split into 3 colored sections
            std::rotate(c.edges.begin(), c.edges.begin() + corners[0], c.edges.end());
            if (c.edges.size() == 1) {
                Edge e = c.edges[0];
                Edge a = e.subsegment(0.0, 1.0 / 3.0);
                Edge b = e.subsegment(1.0 / 3.0, 2.0 / 3.0);
                Edge d = e.subsegment(2.0 / 3.0, 1.0);
                a.color = COLOR_MAGENTA;
                b.color = COLOR_WHITE;
                d.color = COLOR_CYAN;
                c.edges = {a, b, d};
            } else if (c.edges.size() == 2) {
                Edge e0 = c.edges[0];
                Edge e1 = c.edges[1];
                auto s0 = e0.split(0.5);
                auto s1 = e1.split(0.5);
                s0.first.color = COLOR_MAGENTA;
                s0.second.color = COLOR_WHITE;
                s1.first.color = COLOR_WHITE;
                s1.second.color = COLOR_CYAN;
                c.edges = {s0.first, s0.second, s1.first, s1.second};
            } else {
                size_t k = c.edges.size();
                for (size_t i = 0; i < k; ++i) {
                    if (i == 0) c.edges[i].color = COLOR_MAGENTA;
                    else if (i == k - 1) c.edges[i].color = COLOR_CYAN;
                    else c.edges[i].color = COLOR_WHITE;
                }
            }
        } else {
            // >= 2 corners: rotate first corner to index 0
            size_t shift = corners[0];
            std::rotate(c.edges.begin(), c.edges.begin() + shift, c.edges.end());
            for (auto& ci : corners) ci = (ci + m - shift) % m;

            size_t num_runs = corners.size();
            uint8_t first_col = palette[0];
            uint8_t prev_col = COLOR_BLACK;

            for (size_t r = 0; r < num_runs; ++r) {
                size_t start = corners[r];
                size_t end = (r + 1 < num_runs) ? corners[r + 1] : m;
                uint8_t col = palette[r % 3];
                if (r == num_runs - 1 && col == first_col) {
                    // Pick the remaining secondary color different from both prev_col and first_col
                    for (uint8_t p : palette) {
                        if (p != prev_col && p != first_col) {
                            col = p;
                            break;
                        }
                    }
                }
                for (size_t i = start; i < end; ++i) {
                    c.edges[i].color = col;
                }
                prev_col = col;
            }
        }
    }
}

// ============================================================================
// FreeType Outline Extractor + Metric-Preserving Weight Transform
// ============================================================================

struct OutlineBuilder {
    Shape shape;
    Contour current;
    Vec2 pen{0.0, 0.0};
    double scale = 1.0;

    void flush() {
        if (!current.edges.empty()) {
            shape.contours.push_back(std::move(current));
            current.edges.clear();
        }
    }
};

int ft_move_to(const FT_Vector* to, void* user) {
    auto* b = static_cast<OutlineBuilder*>(user);
    b->flush();
    b->pen = {to->x * b->scale, to->y * b->scale};
    return 0;
}

int ft_line_to(const FT_Vector* to, void* user) {
    auto* b = static_cast<OutlineBuilder*>(user);
    Vec2 p = {to->x * b->scale, to->y * b->scale};
    if (length(p - b->pen) > 1e-7) {
        b->current.edges.push_back(Edge::make_line(b->pen, p));
    }
    b->pen = p;
    return 0;
}

int ft_conic_to(const FT_Vector* ctrl, const FT_Vector* to, void* user) {
    auto* b = static_cast<OutlineBuilder*>(user);
    Vec2 c = {ctrl->x * b->scale, ctrl->y * b->scale};
    Vec2 p = {to->x * b->scale, to->y * b->scale};
    if (length(p - b->pen) > 1e-7 || length(c - b->pen) > 1e-7) {
        b->current.edges.push_back(Edge::make_quad(b->pen, c, p));
    }
    b->pen = p;
    return 0;
}

int ft_cubic_to(const FT_Vector* c1, const FT_Vector* c2, const FT_Vector* to, void* user) {
    // Subdivide cubic into 2 quadratics (midpoint approximation) if ever encountered
    auto* b = static_cast<OutlineBuilder*>(user);
    Vec2 p0 = b->pen;
    Vec2 p1 = {c1->x * b->scale, c1->y * b->scale};
    Vec2 p2 = {c2->x * b->scale, c2->y * b->scale};
    Vec2 p3 = {to->x * b->scale, to->y * b->scale};
    Vec2 q0 = p0 * 0.25 + p1 * 0.75;
    Vec2 q1 = p3 * 0.25 + p2 * 0.75;
    Vec2 mid = (q0 + q1) * 0.5;
    b->current.edges.push_back(Edge::make_quad(p0, q0, mid));
    b->current.edges.push_back(Edge::make_quad(mid, q1, p3));
    b->pen = p3;
    return 0;
}

Shape extract_ft_shape(FT_Outline* outline, double upem) {
    OutlineBuilder builder;
    builder.scale = 1.0 / upem;
    FT_Outline_Funcs funcs{};
    funcs.move_to = ft_move_to;
    funcs.line_to = ft_line_to;
    funcs.conic_to = ft_conic_to;
    funcs.cubic_to = ft_cubic_to;
    FT_Outline_Decompose(outline, &funcs, &builder);
    builder.flush();
    return builder.shape;
}

// Transform outline before MSDF so adding +delta preserves exact baseline (y=0)
// and exact cap-height (y=cap_h), while thickening vertical stems by +2*delta
// and horizontal bars by ~+1.8*delta (matching Inter 400 -> 500 -> 600 optical design!).
Shape apply_weight_transform(const Shape& base, double delta, double cap_h) {
    if (std::fabs(delta) < 1e-12) return base;
    double sy = (cap_h - 2.0 * delta) / cap_h;
    auto xform = [&](const Vec2& p) -> Vec2 {
        return {p.x + delta, delta + p.y * sy};
    };
    Shape out = base;
    for (auto& c : out.contours) {
        for (auto& e : c.edges) {
            e.p0 = xform(e.p0);
            e.p1 = xform(e.p1);
            e.p2 = xform(e.p2);
        }
    }
    return out;
}

// ============================================================================
// Synthesized Geometric Vector Outlines for Kodo UI Symbols
// ============================================================================

Contour make_polygon_cw(const std::vector<Vec2>& pts) {
    Contour c;
    for (size_t i = 0; i < pts.size(); ++i) {
        c.edges.push_back(Edge::make_line(pts[i], pts[(i + 1) % pts.size()]));
    }
    return c;
}

Contour make_rect_cw(double x0, double y0, double x1, double y1) {
    return make_polygon_cw({{x0, y0}, {x0, y1}, {x1, y1}, {x1, y0}});
}

Contour make_circle(Vec2 center, double r, bool cw) {
    // 8 quadratic Bezier segments for exact smooth circle (error < 0.03%)
    Contour c;
    constexpr int N = 8;
    double step = (cw ? -1.0 : 1.0) * (2.0 * PI / N);
    double r_ctrl = r / std::cos(PI / N);
    for (int i = 0; i < N; ++i) {
        double a0 = i * step;
        double a1 = (i + 1) * step;
        double am = 0.5 * (a0 + a1);
        Vec2 p0 = {center.x + r * std::cos(a0), center.y + r * std::sin(a0)};
        Vec2 pm = {center.x + r_ctrl * std::cos(am), center.y + r_ctrl * std::sin(am)};
        Vec2 p1 = {center.x + r * std::cos(a1), center.y + r * std::sin(a1)};
        c.edges.push_back(Edge::make_quad(p0, pm, p1));
    }
    return c;
}

// Stroked circular arc from ang0 to ang1 (radians, CCW, ang1 > ang0) with clean flat radial caps
Contour make_stroked_arc(Vec2 center, double r_mid, double stroke, double ang0, double ang1, int segs = 12) {
    double r_out = r_mid + stroke * 0.5;
    double r_in = r_mid - stroke * 0.5;
    Contour c;
    double step = (ang1 - ang0) / segs;
    double cos_half = std::cos(step * 0.5);

    // Outer arc CW (from ang1 down to ang0) -> interior on right
    for (int i = segs - 1; i >= 0; --i) {
        double a_start = ang0 + (i + 1) * step;
        double a_end = ang0 + i * step;
        double a_mid = 0.5 * (a_start + a_end);
        Vec2 p0 = {center.x + r_out * std::cos(a_start), center.y + r_out * std::sin(a_start)};
        Vec2 pm = {center.x + (r_out / cos_half) * std::cos(a_mid), center.y + (r_out / cos_half) * std::sin(a_mid)};
        Vec2 p1 = {center.x + r_out * std::cos(a_end), center.y + r_out * std::sin(a_end)};
        c.edges.push_back(Edge::make_quad(p0, pm, p1));
    }
    // End cap at ang0 (outer -> inner)
    Vec2 cap0_out = {center.x + r_out * std::cos(ang0), center.y + r_out * std::sin(ang0)};
    Vec2 cap0_in  = {center.x + r_in  * std::cos(ang0), center.y + r_in  * std::sin(ang0)};
    c.edges.push_back(Edge::make_line(cap0_out, cap0_in));

    // Inner arc CCW (from ang0 up to ang1)
    for (int i = 0; i < segs; ++i) {
        double a_start = ang0 + i * step;
        double a_end = ang0 + (i + 1) * step;
        double a_mid = 0.5 * (a_start + a_end);
        Vec2 p0 = {center.x + r_in * std::cos(a_start), center.y + r_in * std::sin(a_start)};
        Vec2 pm = {center.x + (r_in / cos_half) * std::cos(a_mid), center.y + (r_in / cos_half) * std::sin(a_mid)};
        Vec2 p1 = {center.x + r_in * std::cos(a_end), center.y + r_in * std::sin(a_end)};
        c.edges.push_back(Edge::make_quad(p0, pm, p1));
    }
    // End cap at ang1 (inner -> outer)
    Vec2 cap1_in  = {center.x + r_in  * std::cos(ang1), center.y + r_in  * std::sin(ang1)};
    Vec2 cap1_out = {center.x + r_out * std::cos(ang1), center.y + r_out * std::sin(ang1)};
    c.edges.push_back(Edge::make_line(cap1_in, cap1_out));
    return c;
}

// Unused helpers removed cleanly for -Wall -Wextra zero-warning builds.

bool synthesize_symbol(uint32_t cp, double cap_h, Shape& out_shape, double& out_advance) {
    const double cy = cap_h * 0.5; // ~0.3638
    const double sw = 0.082;       // Harmonized with Inter-Regular stem (0.0928)

    switch (cp) {
        case 0x21B1: { // ↱ Upwards arrow with tip rightwards (Nav turn right)
            out_advance = 0.78;
            // Vertical stem + top horizontal arm + right arrowhead (clean overlapping parts unioned!)
            double sx = 0.19;
            double y0 = 0.04;
            double y_top = 0.52;
            double x_tip = 0.70;
            double x_head_base = 0.48;
            double hw = sw * 0.5;

            // L-shaped stem (crisp geometric miter corner)
            out_shape.contours.push_back(make_rect_cw(sx - hw, y0, sx + hw, y_top + hw));
            out_shape.contours.push_back(make_rect_cw(sx - hw, y_top - hw, x_head_base + 0.04, y_top + hw));
            // Crisp right-pointing chevron arrowhead
            out_shape.contours.push_back(make_polygon_cw({
                {x_head_base, y_top + 0.195},
                {x_tip,       y_top},
                {x_head_base, y_top - 0.195}
            }));
            return true;
        }
        case 0x23EE: { // ⏮ Previous track (bar + two left triangles with Semibold-safe separation)
            out_advance = 1.04;
            double hh = 0.27;
            // Left vertical bar
            out_shape.contours.push_back(make_rect_cw(0.06, cy - hh, 0.145, cy + hh));
            // First left-pointing triangle (clean gap from bar)
            out_shape.contours.push_back(make_polygon_cw({
                {0.205, cy},
                {0.555, cy + hh},
                {0.555, cy - hh}
            }));
            // Second left-pointing triangle (clean gap from first triangle)
            out_shape.contours.push_back(make_polygon_cw({
                {0.615, cy},
                {0.965, cy + hh},
                {0.965, cy - hh}
            }));
            return true;
        }
        case 0x23F8: { // ⏸ Pause (two crisp vertical bars)
            out_advance = 0.74;
            double hh = 0.285;
            out_shape.contours.push_back(make_rect_cw(0.135, cy - hh, 0.285, cy + hh));
            out_shape.contours.push_back(make_rect_cw(0.455, cy - hh, 0.605, cy + hh));
            return true;
        }
        case 0x23ED: { // ⏭ Next track (two right triangles + bar with Semibold-safe separation)
            out_advance = 1.04;
            double hh = 0.27;
            // First right-pointing triangle
            out_shape.contours.push_back(make_polygon_cw({
                {0.075, cy + hh},
                {0.425, cy},
                {0.075, cy - hh}
            }));
            // Second right-pointing triangle (clean gap)
            out_shape.contours.push_back(make_polygon_cw({
                {0.485, cy + hh},
                {0.835, cy},
                {0.485, cy - hh}
            }));
            // Right vertical bar (clean gap)
            out_shape.contours.push_back(make_rect_cw(0.895, cy - hh, 0.98, cy + hh));
            return true;
        }
        case 0x25CE: { // ◎ Bullseye (Commander Push: outer ring + center dot)
            out_advance = 0.86;
            Vec2 c{0.43, cy};
            out_shape.contours.push_back(make_circle(c, 0.34, true));
            out_shape.contours.push_back(make_circle(c, 0.34 - sw, false));
            out_shape.contours.push_back(make_circle(c, 0.13, true));
            return true;
        }
        case 0x2302: { // ⌂ House / Home (clean architectural Kodo outline)
            out_advance = 0.86;
            double cx = 0.43;
            double y_bot = 0.04;
            double y_eave = 0.40;
            double y_peak = 0.70;
            double x_eave_l = 0.08;
            double x_eave_r = 0.78;
            double x_wall_l = 0.19;
            double x_wall_r = 0.67;

            // Roof two pitched strokes + miter cap via circle/polygon union
            out_shape.contours.push_back(make_polygon_cw({
                {x_eave_l, y_eave - 0.03},
                {cx, y_peak + 0.035},
                {x_eave_r, y_eave - 0.03},
                {x_eave_r - 0.045, y_eave - 0.09},
                {cx, y_peak - 0.065},
                {x_eave_l + 0.045, y_eave - 0.09}
            }));
            // Left wall, right wall, bottom sill
            out_shape.contours.push_back(make_rect_cw(x_wall_l, y_bot, x_wall_l + sw, y_eave + 0.05));
            out_shape.contours.push_back(make_rect_cw(x_wall_r - sw, y_bot, x_wall_r, y_eave + 0.05));
            out_shape.contours.push_back(make_rect_cw(x_wall_l, y_bot, x_wall_r, y_bot + sw));
            return true;
        }
        case 0x23FB: { // ⏻ IEC Power symbol (open circle + top vertical stem, Semibold-safe gap)
            out_advance = 0.86;
            Vec2 c{0.43, cy - 0.015};
            // Gap of ±48 deg around 90 deg (top = pi/2) so center stem stays cleanly separated at 18px Semibold
            double a0 = 138.0 * PI / 180.0;
            double a1 = 402.0 * PI / 180.0;
            out_shape.contours.push_back(make_stroked_arc(c, 0.295, sw, a0, a1, 14));
            // Center vertical stem
            double hw = sw * 0.50;
            out_shape.contours.push_back(make_rect_cw(c.x - hw, c.y + 0.02, c.x + hw, cap_h + 0.02));
            return true;
        }
        case 0x25C1: { // ◁ Hollow left triangle (Back icon)
            out_advance = 0.78;
            double x_tip = 0.11;
            double x_base = 0.65;
            double hh = 0.30;
            // Outer CW triangle + inner CCW cutout triangle
            out_shape.contours.push_back(make_polygon_cw({
                {x_tip, cy},
                {x_base, cy + hh},
                {x_base, cy - hh}
            }));
            double inset_x = 0.145;
            double inset_r = 0.085;
            double inset_h = hh - 0.13;
            out_shape.contours.push_back(make_polygon_cw({
                {x_tip + inset_x, cy},
                {x_base - inset_r, cy - inset_h},
                {x_base - inset_r, cy + inset_h}
            }));
            return true;
        }
        case 0x25B6: { // ▶ Filled play right triangle
            out_advance = 0.74;
            double hh = 0.285;
            out_shape.contours.push_back(make_polygon_cw({
                {0.14, cy + hh},
                {0.64, cy},
                {0.14, cy - hh}
            }));
            return true;
        }
        case 0x25C0: { // ◀ Filled left triangle
            out_advance = 0.74;
            double hh = 0.285;
            out_shape.contours.push_back(make_polygon_cw({
                {0.10, cy},
                {0.60, cy + hh},
                {0.60, cy - hh}
            }));
            return true;
        }
        case 0x25CF: { // ● Filled circle dot
            out_advance = 0.68;
            out_shape.contours.push_back(make_circle({0.34, cy}, 0.23, true));
            return true;
        }
        case 0x2212: { // − Mathematical minus sign
            out_advance = 0.66;
            double hw = sw * 0.52;
            out_shape.contours.push_back(make_rect_cw(0.09, cy - hw, 0.57, cy + hw));
            return true;
        }
        case 0xFFFD: { //  Clean Kodo fallback glyph (hollow crisp rectangular frame + center dot)
            out_advance = 0.66;
            double x0 = 0.09, x1 = 0.57;
            double y0 = 0.02, y1 = cap_h - 0.02;
            double t = 0.072;
            out_shape.contours.push_back(make_rect_cw(x0, y0, x1, y1));
            // Inner CCW cutout
            out_shape.contours.push_back(make_polygon_cw({
                {x0 + t, y0 + t},
                {x1 - t, y0 + t},
                {x1 - t, y1 - t},
                {x0 + t, y1 - t}
            }));
            // Crisp center diamond dot
            double cx = 0.5 * (x0 + x1);
            double r = 0.08;
            out_shape.contours.push_back(make_polygon_cw({
                {cx, cy + r}, {cx + r, cy}, {cx, cy - r}, {cx - r, cy}
            }));
            return true;
        }
        default:
            return false;
    }
}

// ============================================================================
// MSDF Rasterization + Error Correction
// ============================================================================

struct MsdfCell {
    int w = 0;
    int h = 0;
    // Normalized [0, 1] floats per channel + exact true single-channel SDF
    std::vector<std::array<float, 3>> msd;
    std::vector<float> true_sd;
    // Final quantized RGB8
    std::vector<uint8_t> rgb;
    // Plane bounds (Y-down relative to baseline) in em units
    double plane_left = 0.0;
    double plane_top = 0.0;
    double plane_right = 0.0;
    double plane_bottom = 0.0;
};

struct FlatEdge {
    Edge edge;
    BBox bb;
};

MsdfCell generate_msdf(
    const Shape& shape,
    double delta_em,
    double glyph_px,
    double px_range,
    double pad_px)
{
    MsdfCell cell;
    BBox ink = shape.bbox();
    if (!ink.valid()) return cell;

    // Expand tight ink bbox by dilation delta so dilated outline never clips
    double expand = std::max(0.0, delta_em);
    double x_min = ink.min_x - expand;
    double x_max = ink.max_x + expand;
    double y_min = ink.min_y - expand;
    double y_max = ink.max_y + expand;

    // Center ink inside integer texel grid with >= pad_px outside ink to outermost texel center
    int iw = static_cast<int>(std::ceil((x_max - x_min) * glyph_px + 2.0 * pad_px)) + 1;
    int ih = static_cast<int>(std::ceil((y_max - y_min) * glyph_px + 2.0 * pad_px)) + 1;
    iw = std::max(iw, 4);
    ih = std::max(ih, 4);

    double cx = 0.5 * (x_min + x_max);
    double cy = 0.5 * (y_min + y_max);
    double half_w_em = 0.5 * (iw - 1) / glyph_px;
    double half_h_em = 0.5 * (ih - 1) / glyph_px;

    cell.w = iw;
    cell.h = ih;
    cell.plane_left   = cx - half_w_em;
    cell.plane_right  = cx + half_w_em;
    cell.plane_top    = -(cy + half_h_em); // Y-down relative to baseline
    cell.plane_bottom = -(cy - half_h_em);

    cell.msd.resize(iw * ih);
    cell.true_sd.resize(iw * ih);
    cell.rgb.resize(iw * ih * 3);

    std::vector<FlatEdge> edges;
    for (const auto& c : shape.contours) {
        for (const auto& e : c.edges) {
            edges.push_back({e, e.bbox()});
        }
    }

    double range_em = px_range / glyph_px;
    double inv_range_em = 1.0 / range_em;

    for (int j = 0; j < ih; ++j) {
        double em_y = (cy + half_h_em) - j / glyph_px;
        for (int i = 0; i < iw; ++i) {
            double em_x = (cx - half_w_em) + i / glyph_px;
            Vec2 p{em_x, em_y};

            SignedDistance min_r, min_g, min_b, min_all;
            const Edge* edge_r = nullptr; double tr = 0.0;
            const Edge* edge_g = nullptr; double tg = 0.0;
            const Edge* edge_b = nullptr; double tb = 0.0;

            for (const auto& fe : edges) {
                double t = 0.0;
                SignedDistance sd = fe.edge.signed_distance(p, t);
                if (sd.closer_than(min_all)) {
                    min_all = sd;
                }
                if ((fe.edge.color & COLOR_RED) && sd.closer_than(min_r)) {
                    min_r = sd; edge_r = &fe.edge; tr = t;
                }
                if ((fe.edge.color & COLOR_GREEN) && sd.closer_than(min_g)) {
                    min_g = sd; edge_g = &fe.edge; tg = t;
                }
                if ((fe.edge.color & COLOR_BLUE) && sd.closer_than(min_b)) {
                    min_b = sd; edge_b = &fe.edge; tb = t;
                }
            }

            double dr = edge_r ? edge_r->pseudo_distance(p, min_r, tr) : -1e30;
            double dg = edge_g ? edge_g->pseudo_distance(p, min_g, tg) : -1e30;
            double db = edge_b ? edge_b->pseudo_distance(p, min_b, tb) : -1e30;
            double dt = min_all.dist;

            // Apply analytical optical dilation offset (+delta_em) before range normalization
            double nr = (dr + delta_em) * inv_range_em + 0.5;
            double ng = (dg + delta_em) * inv_range_em + 0.5;
            double nb = (db + delta_em) * inv_range_em + 0.5;
            double nt = (dt + delta_em) * inv_range_em + 0.5;

            size_t idx = static_cast<size_t>(j) * iw + i;
            cell.msd[idx] = {
                static_cast<float>(clampd(nr, 0.0, 1.0)),
                static_cast<float>(clampd(ng, 0.0, 1.0)),
                static_cast<float>(clampd(nb, 0.0, 1.0))
            };
            cell.true_sd[idx] = static_cast<float>(clampd(nt, 0.0, 1.0));
        }
    }

    // MSDF Error Correction Pass:
    // 1. Protect against direct sign inversion where pseudo-distances at ultra-acute corners flip sign.
    // 2. Detect neighbor channel clashes where bilinear midpoint median disagrees with exact midpoint true_sd.
    std::vector<uint8_t> fix_mask(iw * ih, 0);

    // Step 1: Direct sign inversion check (outside a tiny corner-tolerance band)
    for (int j = 0; j < ih; ++j) {
        for (int i = 0; i < iw; ++i) {
            size_t idx = static_cast<size_t>(j) * iw + i;
            auto c = cell.msd[idx];
            double m = median3(c[0], c[1], c[2]);
            double t = cell.true_sd[idx];
            // Only flag a large true-sign inversion far from corner geometry
            if (((m >= 0.5) != (t >= 0.5)) && std::fabs(m - t) > 0.25 && std::fabs(t - 0.5) > 0.15) {
                cell.msd[idx] = {static_cast<float>(t), static_cast<float>(t), static_cast<float>(t)};
            }
        }
    }

    // Step 2: Bilinear channel-clash detection across adjacent pairs
    const double clash_thresh = 1.001 / px_range;
    auto check_pair = [&](int x0, int y0, int x1, int y1) {
        size_t i0 = static_cast<size_t>(y0) * iw + x0;
        size_t i1 = static_cast<size_t>(y1) * iw + x1;
        const auto& a = cell.msd[i0];
        const auto& b = cell.msd[i1];

        // Count channels that jump by more than clash_thresh
        int jumps = 0;
        int jump_ch[3];
        for (int ch = 0; ch < 3; ++ch) {
            if (std::fabs(a[ch] - b[ch]) > clash_thresh) {
                jump_ch[jumps++] = ch;
            }
        }
        if (jumps < 2) return;

        // Evaluate exact bilinear midpoint of MSDF vs midpoint exact analytical true_sd
        double mr = 0.5 * (a[0] + b[0]);
        double mg = 0.5 * (a[1] + b[1]);
        double mb = 0.5 * (a[2] + b[2]);
        double mid_msd = median3(mr, mg, mb);

        // Check if two jumping channels actually cross 0.5 in opposite directions (classic MSDF clash!)
        bool opposite_cross = false;
        for (int p = 0; p < jumps; ++p) {
            for (int q = p + 1; q < jumps; ++q) {
                double d1 = b[jump_ch[p]] - a[jump_ch[p]];
                double d2 = b[jump_ch[q]] - a[jump_ch[q]];
                if (d1 * d2 < 0.0) opposite_cross = true;
            }
        }
        if (!opposite_cross) return;

        // Compute exact analytical true_sd at the midpoint in em coordinates
        double mid_em_x = (cx - half_w_em) + (0.5 * (x0 + x1)) / glyph_px;
        double mid_em_y = (cy + half_h_em) - (0.5 * (y0 + y1)) / glyph_px;
        Vec2 mp{mid_em_x, mid_em_y};
        SignedDistance min_mid;
        for (const auto& fe : edges) {
            double dummy_t = 0.0;
            SignedDistance sd = fe.edge.signed_distance(mp, dummy_t);
            if (sd.closer_than(min_mid)) min_mid = sd;
        }
        double mid_true = clampd((min_mid.dist + delta_em) * inv_range_em + 0.5, 0.0, 1.0);

        if (((mid_msd >= 0.5) != (mid_true >= 0.5)) && std::fabs(mid_msd - mid_true) > 0.08) {
            // Collapse the endpoint whose median disagrees more or deviates more from its own channels
            double ma = median3(a[0], a[1], a[2]);
            double mbv = median3(b[0], b[1], b[2]);
            double spread_a = std::max({std::fabs(a[0] - ma), std::fabs(a[1] - ma), std::fabs(a[2] - ma)});
            double spread_b = std::max({std::fabs(b[0] - mbv), std::fabs(b[1] - mbv), std::fabs(b[2] - mbv)});
            if (spread_a >= spread_b) fix_mask[i0] = 1;
            else fix_mask[i1] = 1;
        }
    };

    for (int j = 0; j < ih; ++j) {
        for (int i = 0; i < iw; ++i) {
            if (i + 1 < iw) check_pair(i, j, i + 1, j);
            if (j + 1 < ih) check_pair(i, j, i, j + 1);
        }
    }

    for (size_t idx = 0; idx < static_cast<size_t>(iw * ih); ++idx) {
        if (fix_mask[idx]) {
            const auto& c = cell.msd[idx];
            float m = static_cast<float>(median3(c[0], c[1], c[2]));
            cell.msd[idx] = {m, m, m};
        }
        for (int ch = 0; ch < 3; ++ch) {
            int v = static_cast<int>(std::lround(clampd(cell.msd[idx][ch], 0.0, 1.0) * 255.0));
            cell.rgb[idx * 3 + ch] = static_cast<uint8_t>(std::max(0, std::min(255, v)));
        }
    }

    return cell;
}

// ============================================================================
// MaxRects (Best Short Side Fit) Atlas Packer
// ============================================================================

struct Rect {
    int x = 0, y = 0, w = 0, h = 0;
};

class MaxRectsPacker {
public:
    MaxRectsPacker(int width, int height) {
        free_rects_.push_back({0, 0, width, height});
    }

    bool insert(int w, int h, Rect& out) {
        // Bottom-Left (Top-Left) placement rule avoids wasting a top strip behind one tall glyph!
        int best_y = std::numeric_limits<int>::max();
        int best_x = std::numeric_limits<int>::max();
        Rect best{};
        bool found = false;

        for (const auto& fr : free_rects_) {
            if (fr.w >= w && fr.h >= h) {
                int top_y = fr.y + h;
                if (top_y < best_y || (top_y == best_y && fr.x < best_x)) {
                    best = {fr.x, fr.y, w, h};
                    best_y = top_y;
                    best_x = fr.x;
                    found = true;
                }
            }
        }
        if (!found) return false;

        out = best;
        // Split overlapping free rects
        size_t n = free_rects_.size();
        for (size_t i = 0; i < n; ) {
            if (split_free(free_rects_[i], best)) {
                free_rects_.erase(free_rects_.begin() + i);
                --n;
            } else {
                ++i;
            }
        }
        prune_free();
        return true;
    }

private:
    std::vector<Rect> free_rects_;

    bool split_free(const Rect& fr, const Rect& used) {
        if (used.x >= fr.x + fr.w || used.x + used.w <= fr.x ||
            used.y >= fr.y + fr.h || used.y + used.h <= fr.y) {
            return false;
        }
        if (used.x < fr.x + fr.w && used.x + used.w > fr.x) {
            if (used.y > fr.y && used.y < fr.y + fr.h) {
                free_rects_.push_back({fr.x, fr.y, fr.w, used.y - fr.y});
            }
            if (used.y + used.h < fr.y + fr.h) {
                free_rects_.push_back({fr.x, used.y + used.h, fr.w, (fr.y + fr.h) - (used.y + used.h)});
            }
        }
        if (used.y < fr.y + fr.h && used.y + used.h > fr.y) {
            if (used.x > fr.x && used.x < fr.x + fr.w) {
                free_rects_.push_back({fr.x, fr.y, used.x - fr.x, fr.h});
            }
            if (used.x + used.w < fr.x + fr.w) {
                free_rects_.push_back({used.x + used.w, fr.y, (fr.x + fr.w) - (used.x + used.w), fr.h});
            }
        }
        return true;
    }

    static bool is_contained(const Rect& a, const Rect& b) {
        return a.x >= b.x && a.y >= b.y &&
               a.x + a.w <= b.x + b.w && a.y + a.h <= b.y + b.h;
    }

    void prune_free() {
        for (size_t i = 0; i < free_rects_.size(); ++i) {
            for (size_t j = i + 1; j < free_rects_.size(); ++j) {
                if (is_contained(free_rects_[i], free_rects_[j])) {
                    free_rects_.erase(free_rects_.begin() + i);
                    --i;
                    break;
                }
                if (is_contained(free_rects_[j], free_rects_[i])) {
                    free_rects_.erase(free_rects_.begin() + j);
                    --j;
                }
            }
        }
    }
};

// ============================================================================
// PNG Writer
// ============================================================================

bool write_png_rgb(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) {
        std::fprintf(stderr, "Failed to open %s for writing\n", path.c_str());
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
    png_set_IHDR(png, info, w, h, 8, PNG_COLOR_TYPE_RGB,
                 PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);

    std::vector<png_bytep> rows(h);
    for (int y = 0; y < h; ++y) {
        rows[y] = const_cast<png_bytep>(&rgb[static_cast<size_t>(y) * w * 3]);
    }
    png_write_image(png, rows.data());
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    std::fclose(fp);
    return true;
}

// ============================================================================
// Baked Glyph Record & Exact CPU MSDF Specimen Renderer
// ============================================================================

struct BakedGlyph {
    uint32_t codepoint = 0;
    uint8_t weight = 0;
    double advance = 0.0;
    MsdfCell cell;
    int atlas_x = 0;
    int atlas_y = 0;
    double uv_left = 0.0;
    double uv_top = 0.0;
    double uv_right = 0.0;
    double uv_bottom = 0.0;
    bool from_ttf = false;
    FT_UInt ft_gid = 0;
};

struct AtlasData {
    int width = 1024;
    int height = 512;
    double px_range = 4.0;
    double glyph_px = 32.0;
    double ascender = 0.96875;
    double descender = -0.2412109375;
    double cap_height = 0.7275390625;
    std::vector<uint8_t> rgb;
    std::vector<BakedGlyph> glyphs;

    const BakedGlyph* lookup(uint8_t w, uint32_t cp) const {
        auto key = std::make_pair(w, cp);
        auto it = std::lower_bound(glyphs.begin(), glyphs.end(), key,
            [](const BakedGlyph& g, const std::pair<uint8_t, uint32_t>& k) {
                return std::make_pair(g.weight, g.codepoint) < k;
            });
        if (it != glyphs.end() && it->weight == w && it->codepoint == cp) {
            return &(*it);
        }
        return nullptr;
    }

    // Exact bilinear texture2D(uAtlas, vec2(u, v)).rgb matching OpenGL GL_LINEAR
    std::array<double, 3> sample_linear(double u, double v) const {
        double fx = clampd(u * width - 0.5, 0.0, width - 1.0);
        double fy = clampd(v * height - 0.5, 0.0, height - 1.0);
        int x0 = static_cast<int>(std::floor(fx));
        int y0 = static_cast<int>(std::floor(fy));
        int x1 = std::min(x0 + 1, width - 1);
        int y1 = std::min(y0 + 1, height - 1);
        double tx = fx - x0;
        double ty = fy - y0;

        std::array<double, 3> out{0.0, 0.0, 0.0};
        for (int ch = 0; ch < 3; ++ch) {
            double c00 = rgb[(static_cast<size_t>(y0) * width + x0) * 3 + ch] / 255.0;
            double c10 = rgb[(static_cast<size_t>(y0) * width + x1) * 3 + ch] / 255.0;
            double c01 = rgb[(static_cast<size_t>(y1) * width + x0) * 3 + ch] / 255.0;
            double c11 = rgb[(static_cast<size_t>(y1) * width + x1) * 3 + ch] / 255.0;
            double c0 = c00 * (1.0 - tx) + c10 * tx;
            double c1 = c01 * (1.0 - tx) + c11 * tx;
            out[ch] = c0 * (1.0 - ty) + c1 * ty;
        }
        return out;
    }
};

// Decode UTF-8 string into Unicode codepoints
std::vector<uint32_t> decode_utf8(const std::string& s) {
    std::vector<uint32_t> out;
    size_t i = 0;
    while (i < s.size()) {
        uint8_t b = static_cast<uint8_t>(s[i]);
        if (b < 0x80) {
            out.push_back(b);
            i += 1;
        } else if ((b & 0xE0) == 0xC0 && i + 1 < s.size()) {
            uint32_t cp = ((b & 0x1F) << 6) | (static_cast<uint8_t>(s[i + 1]) & 0x3F);
            out.push_back(cp);
            i += 2;
        } else if ((b & 0xF0) == 0xE0 && i + 2 < s.size()) {
            uint32_t cp = ((b & 0x0F) << 12) |
                          ((static_cast<uint8_t>(s[i + 1]) & 0x3F) << 6) |
                          (static_cast<uint8_t>(s[i + 2]) & 0x3F);
            out.push_back(cp);
            i += 3;
        } else if ((b & 0xF8) == 0xF0 && i + 3 < s.size()) {
            uint32_t cp = ((b & 0x07) << 18) |
                          ((static_cast<uint8_t>(s[i + 1]) & 0x3F) << 12) |
                          ((static_cast<uint8_t>(s[i + 2]) & 0x3F) << 6) |
                          (static_cast<uint8_t>(s[i + 3]) & 0x3F);
            out.push_back(cp);
            i += 4;
        } else {
            i += 1;
        }
    }
    return out;
}

struct Canvas {
    int w, h;
    std::vector<uint8_t> rgb;

    Canvas(int width, int height) : w(width), h(height), rgb(width * height * 3, 0) {}

    void blend_px(int x, int y, double r, double g, double b, double a) {
        if (x < 0 || x >= w || y < 0 || y >= h || a <= 0.001) return;
        size_t idx = (static_cast<size_t>(y) * w + x) * 3;
        double dr = rgb[idx + 0] / 255.0;
        double dg = rgb[idx + 1] / 255.0;
        double db = rgb[idx + 2] / 255.0;
        double or_ = r * a + dr * (1.0 - a);
        double og_ = g * a + dg * (1.0 - a);
        double ob_ = b * a + db * (1.0 - a);
        rgb[idx + 0] = static_cast<uint8_t>(std::lround(clampd(or_, 0.0, 1.0) * 255.0));
        rgb[idx + 1] = static_cast<uint8_t>(std::lround(clampd(og_, 0.0, 1.0) * 255.0));
        rgb[idx + 2] = static_cast<uint8_t>(std::lround(clampd(ob_, 0.0, 1.0) * 255.0));
    }

    void fill_rect(int x0, int y0, int x1, int y1, double r, double g, double b, double a) {
        for (int y = std::max(0, y0); y < std::min(h, y1); ++y) {
            for (int x = std::max(0, x0); x < std::min(w, x1); ++x) {
                blend_px(x, y, r, g, b, a);
            }
        }
    }

    // Exact GLSL ES 1.00 MSDF shader text draw!
    double draw_msdf_text(
        const AtlasData& atlas,
        const std::string& utf8,
        double x,
        double baseline_y,
        uint8_t weight,
        double size_px,
        double r, double g, double b, double a = 1.0)
    {
        double pen_x = x;
        double screen_px_range = std::max(atlas.px_range * (size_px / atlas.glyph_px), 1.0);
        auto cps = decode_utf8(utf8);
        for (uint32_t cp : cps) {
            const BakedGlyph* gl = atlas.lookup(weight, cp);
            if (!gl) gl = atlas.lookup(weight, 0xFFFD);
            if (!gl) continue;

            if (gl->uv_right > gl->uv_left && gl->uv_bottom > gl->uv_top) {
                double x0 = pen_x + gl->cell.plane_left * size_px;
                double x1 = pen_x + gl->cell.plane_right * size_px;
                double y0 = baseline_y + gl->cell.plane_top * size_px;
                double y1 = baseline_y + gl->cell.plane_bottom * size_px;

                int ix0 = std::max(0, static_cast<int>(std::floor(x0)));
                int ix1 = std::min(w - 1, static_cast<int>(std::ceil(x1)));
                int iy0 = std::max(0, static_cast<int>(std::floor(y0)));
                int iy1 = std::min(h - 1, static_cast<int>(std::ceil(y1)));

                for (int py = iy0; py <= iy1; ++py) {
                    double sy_f = (py + 0.5 - y0) / (y1 - y0);
                    if (sy_f < 0.0 || sy_f > 1.0) continue;
                    double v = gl->uv_top + sy_f * (gl->uv_bottom - gl->uv_top);
                    for (int px = ix0; px <= ix1; ++px) {
                        double sx_f = (px + 0.5 - x0) / (x1 - x0);
                        if (sx_f < 0.0 || sx_f > 1.0) continue;
                        double u = gl->uv_left + sx_f * (gl->uv_right - gl->uv_left);
                        auto msd = atlas.sample_linear(u, v);
                        double sd = median3(msd[0], msd[1], msd[2]);
                        double screen_px_dist = screen_px_range * (sd - 0.5);
                        double alpha = clampd(screen_px_dist + 0.5, 0.0, 1.0) * a;
                        if (alpha >= 0.004) {
                            blend_px(px, py, r, g, b, alpha);
                        }
                    }
                }
            }
            pen_x += gl->advance * size_px;
        }
        return pen_x - x;
    }
};

void render_specimen_png(const AtlasData& atlas, const std::string& path) {
    const int W = 1360;
    const int H = 1080;
    Canvas c(W, H); // Pure #000000 obsidian!

    // Header
    c.draw_msdf_text(atlas, "GREENLIGHT OS · KODO OBSIDIAN v1.3 · CPU MSDF SPECIMEN (GLSL ES 1.00 MEDIAN3)",
                     36, 44, 1, 18.0, 0.58, 0.64, 0.72, 1.0);
    c.fill_rect(36, 58, W - 36, 59, 1.0, 1.0, 1.0, 0.10);

    // Helper for subtle baseline hairline
    auto baseline_guide = [&](int y) {
        c.fill_rect(36, y, W - 36, y + 1, 0.13, 0.77, 0.37, 0.18);
    };

    // Row 1: 68px Medium 500 + Semibold 600 (Hero FM Frequency & Takeover)
    c.draw_msdf_text(atlas, "68px · Med 500 / Semi 600", 36, 94, 0, 18.0, 0.48, 0.55, 0.65);
    baseline_guide(166);
    double w_freq = c.draw_msdf_text(atlas, "91.5", 36, 166, 1, 68.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "MHz", 36 + w_freq + 12, 166, 0, 26.0, 0.70, 0.75, 0.82);
    c.draw_msdf_text(atlas, "102.7", 360, 166, 2, 68.0, 0.96, 0.98, 1.0);
    c.draw_msdf_text(atlas, "80%", 620, 166, 1, 68.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "+4 dB", 820, 166, 2, 68.0, 0.22, 0.84, 0.52);

    // Row 2: 52px Regular / Medium / Semibold (Home Optical Focal Destination)
    c.fill_rect(36, 190, W - 36, 191, 1.0, 1.0, 1.0, 0.07);
    c.draw_msdf_text(atlas, "52px · Reg 400 / Med 500 / Semi 600", 36, 220, 0, 18.0, 0.48, 0.55, 0.65);
    baseline_guide(278);
    c.draw_msdf_text(atlas, "CarPlay", 36, 278, 0, 52.0, 0.88, 0.91, 0.95);
    c.draw_msdf_text(atlas, "CarPlay", 290, 278, 1, 52.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "CarPlay", 550, 278, 2, 52.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "FM / USB", 820, 278, 1, 52.0, 0.96, 0.84, 0.64);
    c.draw_msdf_text(atlas, "Settings", 1090, 278, 1, 52.0, 0.82, 0.86, 0.92);

    // Row 3: 32px Regular / Medium / Semibold (RDS Callsign & Focused Settings Row)
    c.fill_rect(36, 302, W - 36, 303, 1.0, 1.0, 1.0, 0.07);
    c.draw_msdf_text(atlas, "32px · Reg 400 / Med 500 / Semi 600", 36, 332, 0, 18.0, 0.48, 0.55, 0.65);
    baseline_guide(376);
    c.draw_msdf_text(atlas, "KUSC · Brightness", 36, 376, 0, 32.0, 0.88, 0.91, 0.95);
    c.draw_msdf_text(atlas, "‹  Auto · Car Sync  ›", 390, 376, 1, 32.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "↱ 0.4 mi · Audio", 780, 376, 2, 32.0, 1.0, 1.0, 1.0);

    // Row 4: 22px Regular / Medium / Semibold (RDS Song Text & Secondary Items)
    c.fill_rect(36, 398, W - 36, 399, 1.0, 1.0, 1.0, 0.07);
    c.draw_msdf_text(atlas, "22px · Reg 400 / Med 500 / Semi 600", 36, 426, 0, 18.0, 0.48, 0.55, 0.65);
    baseline_guide(462);
    c.draw_msdf_text(atlas, "Debussy — Clair de Lune…", 36, 462, 0, 22.0, 0.89, 0.91, 0.94);
    c.draw_msdf_text(atlas, "‹  Auto · Car Sync  ›", 390, 462, 1, 22.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "iPhone 17 · Connected · ±2 dB", 710, 462, 2, 22.0, 0.72, 0.95, 0.80);

    // Row 5: 18px Hard Floor (Rule 01 Absolute Minimum)
    c.fill_rect(36, 482, W - 36, 483, 1.0, 1.0, 1.0, 0.07);
    c.draw_msdf_text(atlas, "18px · HARD FLOOR (Reg 400 / Med 500 / Semi 600)", 36, 510, 0, 18.0, 0.48, 0.55, 0.65);
    baseline_guide(542);
    c.draw_msdf_text(atlas, "SAT · DEC 5 · 71°F · STEREO · RDS", 36, 542, 0, 18.0, 0.78, 0.82, 0.88);
    c.draw_msdf_text(atlas, "SAT · DEC 5 · 71°F · 9:41", 430, 542, 1, 18.0, 0.95, 0.97, 1.0);
    c.draw_msdf_text(atlas, "⏮  ⏸  ⏭  ·  ◎ Push  ·  ⌂ Home  ·  ⏻ Sleep", 740, 542, 2, 18.0, 0.95, 0.97, 1.0);

    // Row 6: Tabular Digit Alignment & Full Kodo UI Symbols + Latin-1
    c.fill_rect(36, 562, W - 36, 563, 1.0, 1.0, 1.0, 0.07);
    c.draw_msdf_text(atlas, "TABULAR DIGITS (UNIFORM ADVANCE)", 36, 590, 1, 18.0, 0.48, 0.55, 0.65);
    c.draw_msdf_text(atlas, "KODO UI SYMBOLS, LATIN-1 & FALLBACK (32px / 24px)", 520, 590, 1, 18.0, 0.48, 0.55, 0.65);

    // Draw vertical column guides for 10 tabular digits at 34px Medium
    const BakedGlyph* g0 = atlas.lookup(1, '0');
    double tab_adv = g0 ? g0->advance * 34.0 : 22.0;
    for (int col = 0; col <= 10; ++col) {
        int gx = static_cast<int>(std::lround(36.0 + col * tab_adv));
        c.fill_rect(gx, 606, gx + 1, 738, 0.25, 0.65, 1.0, 0.25);
    }
    c.draw_msdf_text(atlas, "0123456789", 36, 638, 1, 34.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "1111111111", 36, 682, 1, 34.0, 0.22, 0.84, 0.52);
    c.draw_msdf_text(atlas, "8888888888", 36, 726, 1, 34.0, 0.96, 0.84, 0.64);

    // Symbols & Latin-1 across weights (incl. explicit U+FFFD & unmapped codepoint fallback test!)
    c.draw_msdf_text(atlas, "‹  ›  —  …  ↱  ⏮  ⏸  ⏭  ◎  ⌂  ⏻  ◁  ▶  ◀  ●", 520, 642, 0, 32.0, 0.92, 0.95, 1.0);
    c.draw_msdf_text(atlas, "‹  ›  —  …  ↱  ⏮  ⏸  ⏭  ◎  ⌂  ⏻  ◁  ▶  ◀  ●", 520, 686, 1, 32.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "71°F · ±3 dB · 800×480 · Café · Résumé · naïve · \xEF\xBF\xBD", 520, 730, 1, 24.0, 0.86, 0.90, 0.96);

    // Row 7: Corner Sharpness & Weight Comparison Microscope (136px MSDF Magnification!)
    c.fill_rect(36, 754, W - 36, 755, 1.0, 1.0, 1.0, 0.10);
    char micro_hdr[160];
    std::snprintf(micro_hdr, sizeof(micro_hdr),
                  "CORNER & CURVE MICROSCOPE (136px RECONSTRUCTION FROM %.0fpx ATLAS — ZERO BLUR / ZERO ROUNDING)",
                  atlas.glyph_px);
    c.draw_msdf_text(atlas, micro_hdr, 36, 784, 1, 18.0, 0.48, 0.55, 0.65);

    // Regular, Medium, Semibold magnified comparison
    baseline_guide(928);
    c.draw_msdf_text(atlas, "Ae", 36, 928, 0, 136.0, 0.88, 0.92, 0.98);
    c.draw_msdf_text(atlas, "Ae", 236, 928, 1, 136.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "Ae", 446, 928, 2, 136.0, 1.0, 1.0, 1.0);
    c.draw_msdf_text(atlas, "M91", 672, 928, 1, 136.0, 0.96, 0.84, 0.64);
    c.draw_msdf_text(atlas, "↱⏻", 1040, 928, 1, 136.0, 0.22, 0.84, 0.52);

    // Full ASCII sanity strip at bottom (20px Regular + Medium)
    c.fill_rect(36, 956, W - 36, 957, 1.0, 1.0, 1.0, 0.08);
    c.draw_msdf_text(atlas, "ABCDEFGHIJKLMNOPQRSTUVWXYZ  abcdefghijklmnopqrstuvwxyz  0123456789",
                     36, 992, 0, 20.0, 0.82, 0.86, 0.92);
    c.draw_msdf_text(atlas, "!\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~  ÀÁÂÃÄÅÆÇÈÉÊËÌÍÎÏÑÒÓÔÕÖØÙÚÛÜÝßàáâãäåæçèéêëìíîïñòóôõöøùúûüýÿ",
                     36, 1026, 1, 18.0, 0.72, 0.78, 0.86);
    char footer[192];
    std::snprintf(footer, sizeof(footer),
                  "Atlas: %dx%d RGB8 (%.2f MiB) · glyph_px=%.0f · px_range=%.1f · 3 weights x %zu = %zu metrics · Zero OES_standard_derivatives",
                  atlas.width, atlas.height, atlas.rgb.size() / (1024.0 * 1024.0),
                  atlas.glyph_px, atlas.px_range, atlas.glyphs.size() / 3, atlas.glyphs.size());
    c.draw_msdf_text(atlas, footer, 36, 1058, 0, 16.0, 0.45, 0.52, 0.62);

    write_png_rgb(path, W, H, c.rgb);
}

// ============================================================================
// Automated FreeType Ground-Truth Verification (Regular 400)
// ============================================================================

void verify_against_freetype(FT_Face face, const AtlasData& atlas) {
    const int eval_px = 64;
    FT_Set_Pixel_Sizes(face, 0, eval_px);

    double worst_iou = 1.0;
    uint32_t worst_cp = 0;
    int checked = 0;
    int warnings = 0;

    for (const auto& gl : atlas.glyphs) {
        if (gl.weight != 0 || !gl.from_ttf || gl.cell.w == 0) continue;

        if (FT_Load_Glyph(face, gl.ft_gid, FT_LOAD_RENDER | FT_LOAD_NO_HINTING)) continue;
        FT_GlyphSlot slot = face->glyph;
        const FT_Bitmap& bm = slot->bitmap;
        if (bm.width == 0 || bm.rows == 0) continue;

        int pad = 4;
        int gw = static_cast<int>(bm.width) + pad * 2;
        int gh = static_cast<int>(bm.rows) + pad * 2;
        double origin_x = pad - slot->bitmap_left;
        double baseline_y = pad + slot->bitmap_top;

        double screen_px_range = atlas.px_range * (static_cast<double>(eval_px) / atlas.glyph_px);
        double x0 = origin_x + gl.cell.plane_left * eval_px;
        double x1 = origin_x + gl.cell.plane_right * eval_px;
        double y0 = baseline_y + gl.cell.plane_top * eval_px;
        double y1 = baseline_y + gl.cell.plane_bottom * eval_px;

        double inter = 0.0;
        double uni = 0.0;

        for (int py = 0; py < gh; ++py) {
            for (int px = 0; px < gw; ++px) {
                int bx = px - pad;
                int by = py - pad;
                double ft_a = 0.0;
                if (bx >= 0 && bx < static_cast<int>(bm.width) &&
                    by >= 0 && by < static_cast<int>(bm.rows)) {
                    ft_a = bm.buffer[by * bm.pitch + bx] / 255.0;
                }

                double msdf_a = 0.0;
                double sx_f = (px + 0.5 - x0) / (x1 - x0);
                double sy_f = (py + 0.5 - y0) / (y1 - y0);
                if (sx_f >= 0.0 && sx_f <= 1.0 && sy_f >= 0.0 && sy_f <= 1.0) {
                    double u = gl.uv_left + sx_f * (gl.uv_right - gl.uv_left);
                    double v = gl.uv_top + sy_f * (gl.uv_bottom - gl.uv_top);
                    auto msd = atlas.sample_linear(u, v);
                    double sd = median3(msd[0], msd[1], msd[2]);
                    msdf_a = clampd(screen_px_range * (sd - 0.5) + 0.5, 0.0, 1.0);
                }

                inter += std::min(ft_a, msdf_a);
                uni += std::max(ft_a, msdf_a);
            }
        }

        double iou = (uni > 1e-6) ? (inter / uni) : 1.0;
        if (iou < worst_iou) {
            worst_iou = iou;
            worst_cp = gl.codepoint;
        }
        if (iou < 0.85) {
            std::fprintf(stderr, "  [FT-CHECK WARN] U+%04X iou=%.4f\n", gl.codepoint, iou);
            ++warnings;
        }
        ++checked;
    }

    std::printf("[FT-CHECK] Verified %d Regular TTF glyphs @ 64px: worst IoU = %.4f (U+%04X), warnings(<0.85) = %d\n",
                checked, worst_iou, worst_cp, warnings);
}

// ============================================================================
// Rust Code Generator (`atlas_data.rs`)
// ============================================================================

bool write_atlas_rs(const AtlasData& atlas, const std::string& path) {
    std::ofstream f(path);
    if (!f) {
        std::fprintf(stderr, "Failed to open %s for writing\n", path.c_str());
        return false;
    }

    f << "//! Auto-generated offline MSDF atlas metrics & embedded RGB8 pixel data.\n";
    f << "//! Generated by `tools/kodo-atlas-baker/msdf_baker.cpp` from `Inter-Regular.ttf`.\n";
    f << "//! Do not edit by hand — regenerate with `make -C tools/kodo-atlas-baker bake`.\n\n";
    f << "#![allow(clippy::excessive_precision)]\n\n";
    f << "use super::{GlyphMetric, MsdfAtlas};\n\n";
    f << "pub static ATLAS_RGB: &[u8] = include_bytes!(\"../../assets/kodo-msdf-atlas.rgb\");\n\n";

    f << std::fixed << std::setprecision(7);
    f << "pub static BUILTIN_ATLAS: MsdfAtlas = MsdfAtlas {\n";
    f << "    width: " << atlas.width << ",\n";
    f << "    height: " << atlas.height << ",\n";
    f << "    px_range: " << atlas.px_range << "f32,\n";
    f << "    glyph_px: " << atlas.glyph_px << "f32,\n";
    f << "    ascender: " << atlas.ascender << "f32,\n";
    f << "    descender: " << atlas.descender << "f32,\n";
    f << "    cap_height: " << atlas.cap_height << "f32,\n";
    f << "    rgb_pixels: ATLAS_RGB,\n";
    f << "    glyphs: &GLYPHS,\n";
    f << "};\n\n";

    f << "/// Strictly sorted by `(weight, codepoint)` for O(log N) `binary_search_by_key`.\n";
    f << "#[rustfmt::skip]\n";
    f << "pub static GLYPHS: [GlyphMetric; " << atlas.glyphs.size() << "] = [\n";
    for (const auto& g : atlas.glyphs) {
        f << "    GlyphMetric { "
          << "codepoint: 0x" << std::hex << std::uppercase << std::setw(4) << std::setfill('0') << g.codepoint
          << std::dec << std::setfill(' ')
          << ", weight: " << static_cast<int>(g.weight)
          << ", advance: " << g.advance
          << ", plane_left: " << g.cell.plane_left
          << ", plane_top: " << g.cell.plane_top
          << ", plane_right: " << g.cell.plane_right
          << ", plane_bottom: " << g.cell.plane_bottom
          << ", uv_left: " << g.uv_left
          << ", uv_top: " << g.uv_top
          << ", uv_right: " << g.uv_right
          << ", uv_bottom: " << g.uv_bottom
          << " },\n";
    }
    f << "];\n";
    return f.good();
}

} // namespace

int main(int argc, char** argv) {
    std::string font_path;
    std::string out_rgb;
    std::string out_rs;
    std::string out_specimen;
    std::string out_atlas_png;

    for (int i = 1; i + 1 < argc; i += 2) {
        std::string arg = argv[i];
        std::string val = argv[i + 1];
        if (arg == "--font") font_path = val;
        else if (arg == "--out-rgb") out_rgb = val;
        else if (arg == "--out-rs") out_rs = val;
        else if (arg == "--out-specimen") out_specimen = val;
        else if (arg == "--out-atlas-png") out_atlas_png = val;
    }
    if (font_path.empty() || out_rgb.empty() || out_rs.empty()) {
        std::fprintf(stderr, "Usage: %s --font <ttf> --out-rgb <rgb> --out-rs <rs> [--out-specimen <png>] [--out-atlas-png <png>]\n", argv[0]);
        return 1;
    }

    FT_Library ft_lib;
    if (FT_Init_FreeType(&ft_lib)) {
        std::fprintf(stderr, "FT_Init_FreeType failed\n");
        return 1;
    }
    FT_Face face;
    if (FT_New_Face(ft_lib, font_path.c_str(), 0, &face)) {
        std::fprintf(stderr, "FT_New_Face failed for %s\n", font_path.c_str());
        return 1;
    }

    const double upem = static_cast<double>(face->units_per_EM);
    const double ascender = face->ascender / upem;
    const double descender = face->descender / upem;
    double cap_height = 0.7275390625;
    if (auto* os2 = static_cast<TT_OS2*>(FT_Get_Sfnt_Table(face, FT_SFNT_OS2))) {
        if (os2->version >= 2 && os2->sCapHeight > 0) {
            cap_height = os2->sCapHeight / upem;
        }
    }
    std::printf("[MSDF-BAKER] Loaded %s %s (upem=%.0f, asc=%.5f, desc=%.5f, capH=%.5f)\n",
                face->family_name, face->style_name, upem, ascender, descender, cap_height);

    // Build complete target codepoint list
    std::vector<uint32_t> codepoints;
    for (uint32_t c = 0x20; c <= 0x7E; ++c) codepoints.push_back(c);   // Printable ASCII (95)
    for (uint32_t c = 0xA0; c <= 0xFF; ++c) codepoints.push_back(c);   // Latin-1 Supplement (96)
    const uint32_t extras[] = {
        0x2013, // – en-dash
        0x2014, // — em-dash (required)
        0x2018, // ‘ left single quote
        0x2019, // ’ right single quote (iPhone apostrophe)
        0x201C, // “ left double quote
        0x201D, // ” right double quote
        0x2022, // • bullet
        0x2026, // … ellipsis (required)
        0x2039, // ‹ single left chevron (required)
        0x203A, // › single right chevron (required)
        0x21B1, // ↱ nav turn right (required)
        0x2212, // − math minus
        0x2302, // ⌂ home (required)
        0x23ED, // ⏭ next track (required)
        0x23EE, // ⏮ prev track (required)
        0x23F8, // ⏸ pause (required)
        0x23FB, // ⏻ power (required)
        0x25B6, // ▶ play triangle
        0x25C0, // ◀ left triangle
        0x25C1, // ◁ back hollow triangle
        0x25CE, // ◎ commander push bullseye (required)
        0x25CF, // ● filled dot
        0xFFFD, //  clean fallback glyph
    };
    for (uint32_t c : extras) codepoints.push_back(c);
    std::sort(codepoints.begin(), codepoints.end());
    codepoints.erase(std::unique(codepoints.begin(), codepoints.end()), codepoints.end());

    // Look up native OpenType tabular figure glyph IDs ("zero.tf".."nine.tf")
    const char* tf_names[10] = {
        "zero.tf", "one.tf", "two.tf", "three.tf", "four.tf",
        "five.tf", "six.tf", "seven.tf", "eight.tf", "nine.tf"
    };
    FT_UInt tf_gids[10] = {0};
    bool has_all_tf = true;
    for (int d = 0; d < 10; ++d) {
        tf_gids[d] = FT_Get_Name_Index(face, const_cast<FT_String*>(tf_names[d]));
        if (tf_gids[d] == 0) has_all_tf = false;
    }
    std::printf("[MSDF-BAKER] Native OpenType tabular digits (zero.tf..nine.tf): %s\n",
                has_all_tf ? "YES" : "FALLBACK");

    // Extract & resolve base (Regular 400) clean vector outlines for every codepoint
    struct BaseGlyph {
        uint32_t cp = 0;
        Shape clean_shape;
        double base_advance = 0.0;
        bool from_ttf = false;
        FT_UInt ft_gid = 0;
    };

    std::vector<BaseGlyph> base_glyphs(codepoints.size());
    double max_digit_adv = 0.0;

    for (size_t i = 0; i < codepoints.size(); ++i) {
        uint32_t cp = codepoints[i];
        BaseGlyph& bg = base_glyphs[i];
        bg.cp = cp;

        if (cp == 0x00AD) {
            // Soft hyphen: invisible zero-width (clean entry, zero tofu)
            bg.base_advance = 0.0;
            continue;
        }

        FT_UInt gid = 0;
        if (cp >= '0' && cp <= '9' && has_all_tf) {
            gid = tf_gids[cp - '0'];
        } else {
            gid = FT_Get_Char_Index(face, cp);
        }

        char dbg[32];
        std::snprintf(dbg, sizeof(dbg), "U+%04X", cp);

        if (gid != 0) {
            if (FT_Load_Glyph(face, gid, FT_LOAD_NO_SCALE | FT_LOAD_NO_HINTING) == 0) {
                bg.base_advance = face->glyph->metrics.horiAdvance / upem;
                bg.from_ttf = true;
                bg.ft_gid = gid;
                if (face->glyph->outline.n_contours > 0) {
                    Shape raw = extract_ft_shape(&face->glyph->outline, upem);
                    bg.clean_shape = resolve_non_zero_winding(raw, dbg);
                }
            }
        } else {
            Shape raw;
            double adv = 0.6;
            if (synthesize_symbol(cp, cap_height, raw, adv)) {
                bg.base_advance = adv;
                bg.clean_shape = resolve_non_zero_winding(raw, dbg);
            } else {
                std::fprintf(stderr, "[ERROR] Unhandled missing codepoint U+%04X\n", cp);
                return 1;
            }
        }

        if (cp >= '0' && cp <= '9') {
            max_digit_adv = std::max(max_digit_adv, bg.base_advance);
        }
    }

    // Enforce exact tabular uniformity across 0..9 even if fallback font had slight variance
    for (auto& bg : base_glyphs) {
        if (bg.cp >= '0' && bg.cp <= '9') {
            double shift = 0.5 * (max_digit_adv - bg.base_advance);
            if (std::fabs(shift) > 1e-9) {
                for (auto& c : bg.clean_shape.contours) {
                    for (auto& e : c.edges) {
                        e.p0.x += shift; e.p1.x += shift; e.p2.x += shift;
                    }
                }
            }
            bg.base_advance = max_digit_adv;
        }
    }
    std::printf("[MSDF-BAKER] Resolved %zu base outlines (tabular digit adv=%.5f em)\n",
                base_glyphs.size(), max_digit_adv);

    // Weight optical dilation deltas tuned to authentic Inter v4 400 -> 500 -> 600 stem progression:
    // Regular  400: +0.0000 em (native Inter-Regular stem = 0.0928 em / 190 upem)
    // Medium   500: +0.0088 em (+0.0176 em stem => 0.1104 em / 226 upem, crisp executive Medium)
    // Semibold 600: +0.0180 em (+0.0360 em stem => 0.1288 em / 264 upem, bold yet open counters at 18px!)
    constexpr double WEIGHT_DELTAS[3] = {0.0, 0.0088, 0.0180};

    const int ATLAS_W = 1024;
    const int ATLAS_H = 512;
    const double PX_RANGE = 4.0;
    const double PAD_PX = 2.75; // >= px_range/2 (2.0) + 0.75 safety so outer ring is 0.0
    const int GUTTER_PX = 1;

    // Pick highest glyph_px <= 36.0 that fits cleanly in 1024x512 RGB8 (1.50 MiB)
    double chosen_glyph_px = 34.0;
    AtlasData atlas;
    atlas.width = ATLAS_W;
    atlas.height = ATLAS_H;
    atlas.px_range = PX_RANGE;
    atlas.ascender = ascender;
    atlas.descender = descender;
    atlas.cap_height = cap_height;

    bool packed_ok = false;
    for (double try_px : {36.0, 35.0, 34.0, 33.0, 32.0, 30.0, 28.0}) {
        chosen_glyph_px = try_px;
        std::vector<BakedGlyph> all_glyphs(3 * base_glyphs.size());

        // Parallel MSDF baking across CPU threads
        unsigned int nthreads = std::max(1u, std::thread::hardware_concurrency());
        std::vector<std::thread> pool;
        size_t total_jobs = all_glyphs.size();

        auto worker = [&](unsigned int tid) {
            for (size_t job = tid; job < total_jobs; job += nthreads) {
                uint8_t w = static_cast<uint8_t>(job / base_glyphs.size());
                size_t bi = job % base_glyphs.size();
                const BaseGlyph& bg = base_glyphs[bi];
                double delta = WEIGHT_DELTAS[w];

                BakedGlyph out;
                out.codepoint = bg.cp;
                out.weight = w;
                out.from_ttf = bg.from_ttf;
                out.ft_gid = bg.ft_gid;
                // Preserve clean tracking for heavier weights (empty space keeps base advance)
                out.advance = (bg.clean_shape.contours.empty())
                                  ? bg.base_advance
                                  : (bg.base_advance + 2.0 * delta);

                if (!bg.clean_shape.contours.empty()) {
                    Shape s = apply_weight_transform(bg.clean_shape, delta, cap_height);
                    color_edges_simple(s, 3.0);
                    out.cell = generate_msdf(s, delta, chosen_glyph_px, PX_RANGE, PAD_PX);
                }
                all_glyphs[job] = std::move(out);
            }
        };

        for (unsigned int t = 0; t < nthreads; ++t) pool.emplace_back(worker, t);
        for (auto& th : pool) th.join();

        // Sort indices by bounding box height/area descending for optimal MaxRects packing
        std::vector<size_t> order;
        order.reserve(all_glyphs.size());
        for (size_t i = 0; i < all_glyphs.size(); ++i) {
            if (all_glyphs[i].cell.w > 0 && all_glyphs[i].cell.h > 0) {
                order.push_back(i);
            }
        }
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            int ha = all_glyphs[a].cell.h, hb = all_glyphs[b].cell.h;
            if (ha != hb) return ha > hb;
            return all_glyphs[a].cell.w > all_glyphs[b].cell.w;
        });

        MaxRectsPacker packer(ATLAS_W, ATLAS_H);
        bool ok = true;
        int64_t used_area = 0;
        for (size_t idx : order) {
            auto& gl = all_glyphs[idx];
            Rect r;
            if (!packer.insert(gl.cell.w + GUTTER_PX, gl.cell.h + GUTTER_PX, r)) {
                ok = false;
                break;
            }
            gl.atlas_x = r.x;
            gl.atlas_y = r.y;
            used_area += static_cast<int64_t>(r.w) * r.h;
        }

        if (ok) {
            double util = 100.0 * static_cast<double>(used_area) / (ATLAS_W * ATLAS_H);
            std::printf("[MSDF-BAKER] Packed %zu visible glyphs into %dx%d @ glyph_px=%.1f (%.1f%% occupancy)\n",
                        order.size(), ATLAS_W, ATLAS_H, chosen_glyph_px, util);

            atlas.glyph_px = chosen_glyph_px;
            atlas.rgb.assign(static_cast<size_t>(ATLAS_W) * ATLAS_H * 3, 0);

            for (auto& gl : all_glyphs) {
                if (gl.cell.w > 0 && gl.cell.h > 0) {
                    for (int row = 0; row < gl.cell.h; ++row) {
                        size_t dst_off = (static_cast<size_t>(gl.atlas_y + row) * ATLAS_W + gl.atlas_x) * 3;
                        size_t src_off = static_cast<size_t>(row) * gl.cell.w * 3;
                        std::memcpy(&atlas.rgb[dst_off], &gl.cell.rgb[src_off], gl.cell.w * 3);
                    }
                    // Exact texel-center UVs (zero half-texel drift, zero neighbor bleed!)
                    gl.uv_left   = (gl.atlas_x + 0.5) / ATLAS_W;
                    gl.uv_right  = (gl.atlas_x + gl.cell.w - 0.5) / ATLAS_W;
                    gl.uv_top    = (gl.atlas_y + 0.5) / ATLAS_H;
                    gl.uv_bottom = (gl.atlas_y + gl.cell.h - 0.5) / ATLAS_H;
                }
            }

            // Sort strictly by (weight, codepoint) for O(log N) binary_search_by_key
            std::sort(all_glyphs.begin(), all_glyphs.end(), [](const BakedGlyph& a, const BakedGlyph& b) {
                if (a.weight != b.weight) return a.weight < b.weight;
                return a.codepoint < b.codepoint;
            });
            atlas.glyphs = std::move(all_glyphs);
            packed_ok = true;
            break;
        } else {
            std::printf("[MSDF-BAKER] glyph_px=%.1f did not fit in %dx%d, stepping down...\n",
                        try_px, ATLAS_W, ATLAS_H);
        }
    }

    if (!packed_ok) {
        std::fprintf(stderr, "[ERROR] Could not pack glyphs into %dx%d\n", ATLAS_W, ATLAS_H);
        return 1;
    }

    // Cross-check Regular 400 MSDF reconstruction against FreeType ground truth!
    verify_against_freetype(face, atlas);

    // Write raw RGB8 atlas
    {
        std::ofstream rf(out_rgb, std::ios::binary);
        if (!rf) {
            std::fprintf(stderr, "Failed to open %s\n", out_rgb.c_str());
            return 1;
        }
        rf.write(reinterpret_cast<const char*>(atlas.rgb.data()), atlas.rgb.size());
        std::printf("[MSDF-BAKER] Wrote %s (%zu bytes = %.2f MiB)\n",
                    out_rgb.c_str(), atlas.rgb.size(), atlas.rgb.size() / (1024.0 * 1024.0));
    }

    // Write Rust atlas_data.rs
    if (!write_atlas_rs(atlas, out_rs)) return 1;
    std::printf("[MSDF-BAKER] Wrote %s (%zu GlyphMetric entries)\n", out_rs.c_str(), atlas.glyphs.size());

    // Render CPU MSDF Specimen PNG
    if (!out_specimen.empty()) {
        render_specimen_png(atlas, out_specimen);
        std::printf("[MSDF-BAKER] Wrote specimen PNG: %s\n", out_specimen.c_str());
    }

    // Optional debug visualization of raw MSDF RGB atlas
    if (!out_atlas_png.empty()) {
        write_png_rgb(out_atlas_png, atlas.width, atlas.height, atlas.rgb);
        std::printf("[MSDF-BAKER] Wrote raw atlas PNG: %s\n", out_atlas_png.c_str());
    }

    FT_Done_Face(face);
    FT_Done_FreeType(ft_lib);
    return 0;
}
