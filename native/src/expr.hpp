// EastDynamics native core - setup inputs that are a value, a 1-D map or an expression (ParamSource.cs).
// The C# side parses the expression (Core/Expr.cs) and sends the syntax tree in prefix form; it is evaluated here
// with the same rules (NaN propagation, short-circuit and / or, lazy if, .NET Min / Max semantics).
#pragma once
#include "num.hpp"
#include <vector>

namespace ed {

// Variables a sourced input can read (index in the tree): v (km/h), hf, hr (mm), yaw (deg).
enum ExprVar { VAR_V = 0, VAR_HF = 1, VAR_HR = 2, VAR_YAW = 3, VAR_N = 4 };

struct ExprTree {
    std::vector<double> code; // prefix tree, see expr.cpp
    bool empty() const { return code.empty(); }
    double eval(const double* vars) const;
};

struct ParamSource {
    int mode = 0;      // 0 value, 1 1-D map, 2 expression, 3 coefficient, 4 2-D map
    bool active = false;
    int interp = 0, extrap = 0;   // linear / step / spline; flat / linear / loop
    double inGain = 1, inOffset = 0, outGain = 1, outOffset = 0, coef = 0;
    std::vector<double> xs, ys, M, rows, z;
    ExprTree expr;
    // ParamSource.Table (C#), same arithmetic
    double table(double x) const {
        int n = (int)xs.size(); double x0 = xs[0], x1 = xs[n - 1];
        if (extrap == 2 && x1 > x0) { double w = x1 - x0; x = x0 + Fmod(Fmod(x - x0, w) + w, w); }
        if (x <= x0 || x >= x1) {
            if (extrap == 1) {
                int i = x <= x0 ? 0 : n - 2; double slope = interp == 1 ? 0 : (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]);
                return x <= x0 ? ys[0] + (x - x0) * slope : ys[n - 1] + (x - x1) * slope;
            }
            return x <= x0 ? ys[0] : ys[n - 1];
        }
        int k = bracket(xs.data(), n, x); double h = xs[k + 1] - xs[k], t = (x - xs[k]) / h;
        if (interp == 1) return ys[k];
        if (interp == 2 && (int)M.size() == n) { double a = 1 - t; return a * ys[k] + t * ys[k + 1] + ((a * a * a - a) * M[k] + (t * t * t - t) * M[k + 1]) * h * h / 6; }
        return ys[k] + (ys[k + 1] - ys[k]) * t;
    }
    double table2(double x, double y) const {
        int nc = (int)xs.size(), nr = (int)rows.size();
        double cx = mx(xs[0], mn(xs[nc - 1], x)), cy = mx(rows[0], mn(rows[nr - 1], y));
        int i = bracket(xs.data(), nc, cx), j = bracket(rows.data(), nr, cy);
        double tx = (cx - xs[i]) / (xs[i + 1] - xs[i]), ty = (cy - rows[j]) / (rows[j + 1] - rows[j]);
        double z00 = z[j * nc + i], z01 = z[j * nc + i + 1], z10 = z[(j + 1) * nc + i], z11 = z[(j + 1) * nc + i + 1];
        return (z00 * (1 - tx) + z01 * tx) * (1 - ty) + (z10 * (1 - tx) + z11 * tx) * ty;
    }
    // ParamSource.Eval(fallback, xName, x, vars, yName): vars[0] holds x (the owner's first variable), vars[1] a 2-D map's second.
    double eval(double fallback, const double* vars) const {
        switch (mode) {
            case 1: if (!active) return fallback; return outGain * table(inGain * vars[0] + inOffset) + outOffset;
            case 3: return outGain * (coef * (inGain * vars[0] + inOffset)) + outOffset;
            case 4: { if (!active) return fallback; double y = vars[1]; if (std::isnan(y)) y = 0; return outGain * table2(inGain * vars[0] + inOffset, y) + outOffset; }
            case 2: {
                if (expr.empty()) return fallback;
                double r = expr.eval(vars);
                return std::isnan(r) || std::isinf(r) ? fallback : r;
            }
        }
        return fallback;
    }
    // one-variable sources (the variable in slot 0)
    double eval1(double fallback, double x) const { double v[VAR_N] = {x, NaN(), NaN(), x}; return eval(fallback, v); }
};

} // namespace ed
