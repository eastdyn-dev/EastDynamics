// EastDynamics native core - numerics shared by every module.
// The helpers reproduce the .NET semantics the C# code relies on (NaN propagation of Math.Max / Math.Min,
// numpy-style interpolation with the same bisection), so the native results match the managed ones.
#pragma once
#include <cmath>
#include "fmath.hpp"
#include <vector>
#include <cstddef>

namespace ed {

constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;
constexpr double RAD = 180.0 / PI;
constexpr double G = 9.80665;
inline double NaN() { return std::nan(""); }

// System.Math.Max / Min (double): NaN if either argument is NaN.
inline double mx(double a, double b) { if (a > b) return a; if (std::isnan(a)) return a; return b; }
inline double mn(double a, double b) { if (a < b) return a; if (std::isnan(a)) return a; return b; }
// Stats.Clamp: x < lo ? lo : x > hi ? hi : x (NaN passes through).
inline double clamp(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
// Math.Sign as a double (NaN propagates; .NET would throw).
inline double sgn(double x) { return x > 0 ? 1.0 : x < 0 ? -1.0 : (std::isnan(x) ? x : 0.0); }
inline bool finite(double x) { return std::isfinite(x); }

struct Vec3 {
    double X = 0, Y = 0, Z = 0;
    Vec3() = default;
    Vec3(double x, double y, double z) : X(x), Y(y), Z(z) {}
    Vec3 operator+(const Vec3& b) const { return {X + b.X, Y + b.Y, Z + b.Z}; }
    Vec3 operator-(const Vec3& b) const { return {X - b.X, Y - b.Y, Z - b.Z}; }
    Vec3 operator-() const { return {-X, -Y, -Z}; }
    Vec3 operator*(double s) const { return {X * s, Y * s, Z * s}; }
    Vec3 operator/(double s) const { return {X / s, Y / s, Z / s}; }
    double norm() const { return std::sqrt(X * X + Y * Y + Z * Z); }
};
inline Vec3 operator*(double s, const Vec3& a) { return {a.X * s, a.Y * s, a.Z * s}; }
inline double dot(const Vec3& a, const Vec3& b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) { return {a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X}; }
// Geo.Rodrigues: rotate v about unit axis k by theta.
inline Vec3 rodrigues(const Vec3& v, const Vec3& k, double theta) {
    double c = Cos(theta), s = Sin(theta);
    return v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
}

// Interp.Bracket (identical bisection, so the same cell is chosen at the grid points).
inline int bracket(const double* xs, int n, double x) {
    if (x <= xs[0]) return 0;
    if (x >= xs[n - 1]) return n - 2;
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) { int m = (lo + hi) >> 1; if (xs[m] <= x) lo = m; else hi = m; }
    return lo;
}
// The same cell as bracket() on a uniform grid (x0, 1/h), found in O(1) and confirmed against the grid points.
inline int bracketUniform(const double* xs, int n, double x, double x0, double invH) {
    if (x <= xs[0]) return 0;
    if (x >= xs[n - 1]) return n - 2;
    if (std::isnan(x)) return 0;
    int i = (int)((x - x0) * invH); if (i < 0) i = 0; if (i > n - 2) i = n - 2;
    while (i > 0 && xs[i] > x) i--;
    while (i < n - 2 && xs[i + 1] <= x) i++;
    return i;
}
// A grid that remembers whether it is uniform (kinematic tables are linspaces).
struct Grid {
    std::vector<double> x; double x0 = 0, invH = 0; bool uniform = false;
    void set(const std::vector<double>& v) {
        x = v; uniform = false; int n = (int)x.size(); if (n < 3) return;
        double h = (x[n - 1] - x[0]) / (n - 1); if (!(h > 0)) return;
        for (int i = 0; i < n; i++) if (std::fabs(x[i] - (x[0] + h * i)) > 1e-9 * (std::fabs(x[0]) + std::fabs(x[n - 1]) + 1)) return;
        x0 = x[0]; invH = 1 / h; uniform = true;
    }
    int n() const { return (int)x.size(); }
    int find(double v) const { return uniform ? bracketUniform(x.data(), n(), v, x0, invH) : bracket(x.data(), n(), v); }
    double operator[](int i) const { return x[i]; }
};
// Interp.Lin: linear interpolation, ends held (numpy.interp).
inline double lin(double x, const double* xs, const double* ys, int n) {
    if (n == 0) return NaN();
    if (n == 1) return ys[0];
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    int i = bracket(xs, n, x); double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
    return ys[i] + (ys[i + 1] - ys[i]) * t;
}
// Interp.LinExtrap: linear interpolation, linear extrapolation at the ends.
inline double linExtrap(double x, const double* xs, const double* ys, int n) {
    if (n == 1) return ys[0];
    int i = bracket(xs, n, x); double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
    return ys[i] + (ys[i + 1] - ys[i]) * t;
}

// A 1-D table (x increasing).
struct Curve {
    std::vector<double> x, y;
    int n() const { return (int)x.size(); }
    bool empty() const { return x.empty(); }
    double lin(double v) const { return ed::lin(v, x.data(), y.data(), n()); }
    double linExtrap(double v) const { return ed::linExtrap(v, x.data(), y.data(), n()); }
};

} // namespace ed
