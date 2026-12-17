// EastDynamics native core - expression trees of sourced inputs.
// Node layout (doubles): [kind, size, ...] where size counts the whole node with its children, so a lazy branch can be
// skipped. Kinds: 0 number [v]; 1 variable [index or -1]; 2 unary [op, child] (op 0 '-', 1 '!', 2 '+');
// 3 binary [op, a, b]; 4 call [fn, nargs, args...]; 5 conditional [hasElse, cond, then, (else)].
#include "expr.hpp"
#include <cmath>

namespace ed {

static inline bool truth(double v) { return !std::isnan(v) && v != 0; }

static double evalAt(const double* c, int p, const double* vars);

static double callFn(int fn, const double* a, int n) {
    auto A = [&](int i) { return i < n ? a[i] : NaN(); };
    auto N = [&](int k) { return n == k; };
    switch (fn) {
        case 0: return N(1) ? std::sqrt(A(0)) : NaN();
        case 1: return N(1) ? Exp(A(0)) : NaN();
        case 2: return N(1) ? Log(A(0)) : NaN();
        case 3: return N(1) ? Log10(A(0)) : NaN();
        case 4: return N(1) ? Sin(A(0)) : NaN();
        case 5: return N(1) ? Cos(A(0)) : NaN();
        case 6: return N(1) ? Tan(A(0)) : NaN();
        case 7: return N(1) ? Asin(A(0)) : NaN();
        case 8: return N(1) ? Acos(A(0)) : NaN();
        case 9: return N(1) ? Atan(A(0)) : NaN();
        case 10: return N(2) ? Atan2(A(0), A(1)) : NaN();
        case 11: return N(1) ? std::fabs(A(0)) : NaN();
        case 12: return N(1) ? sgn(A(0)) : NaN();
        case 13: { // Enumerable.Min(double): NaN propagates
            if (n < 1) return NaN(); double v = a[0];
            for (int i = 1; i < n; i++) if (a[i] < v || std::isnan(a[i])) v = a[i];
            return v;
        }
        case 14: { // Enumerable.Max(double): NaN is the smallest value
            if (n < 1) return NaN(); double v = a[0];
            for (int i = 1; i < n; i++) if (a[i] > v || std::isnan(v)) v = a[i];
            return v;
        }
        case 15: return N(3) ? mx(A(1), mn(A(2), A(0))) : NaN();
        case 16: return N(2) ? Pow(A(0), A(1)) : NaN();
        case 17: return N(1) ? std::floor(A(0)) : NaN();
        case 18: return N(1) ? std::ceil(A(0)) : NaN();
        case 19: return N(1) ? std::nearbyint(A(0)) : NaN(); // Math.Round: half to even
        case 20: return N(3) ? (truth(A(0)) ? A(1) : A(2)) : NaN();
        case 21: return N(3) ? (std::isnan(A(0)) ? NaN() : (A(0) >= A(1) && A(0) <= A(2) ? 1.0 : 0.0)) : NaN();
    }
    return NaN();
}

static double binOp(int op, double a, double b) {
    switch (op) {
        case 0: return a + b;
        case 1: return a - b;
        case 2: return a * b;
        case 3: return a / b;
        case 4: return Fmod(a, b);
        case 5: return Pow(a, b);
        case 6: return std::isnan(a) || std::isnan(b) ? NaN() : a < b ? 1 : 0;
        case 7: return std::isnan(a) || std::isnan(b) ? NaN() : a <= b ? 1 : 0;
        case 8: return std::isnan(a) || std::isnan(b) ? NaN() : a > b ? 1 : 0;
        case 9: return std::isnan(a) || std::isnan(b) ? NaN() : a >= b ? 1 : 0;
        case 10: return std::isnan(a) || std::isnan(b) ? NaN() : a == b ? 1 : 0;
        case 11: return std::isnan(a) || std::isnan(b) ? NaN() : a != b ? 1 : 0;
    }
    return NaN();
}

static double evalAt(const double* c, int p, const double* vars) {
    int kind = (int)c[p];
    switch (kind) {
        case 0: return c[p + 2];
        case 1: { int i = (int)c[p + 2]; return i >= 0 && i < VAR_N ? vars[i] : NaN(); }
        case 2: {
            int op = (int)c[p + 2]; double a = evalAt(c, p + 3, vars);
            return op == 0 ? -a : op == 1 ? (truth(a) ? 0.0 : 1.0) : a;
        }
        case 3: {
            int op = (int)c[p + 2]; int pa = p + 3; int pb = pa + (int)c[pa + 1];
            if (op == 12) { double l = evalAt(c, pa, vars); if (std::isnan(l)) return NaN(); return !truth(l) ? 0.0 : (truth(evalAt(c, pb, vars)) ? 1.0 : 0.0); }
            if (op == 13) { double l = evalAt(c, pa, vars); if (std::isnan(l)) return NaN(); return truth(l) ? 1.0 : (truth(evalAt(c, pb, vars)) ? 1.0 : 0.0); }
            double a = evalAt(c, pa, vars), b = evalAt(c, pb, vars);
            return binOp(op, a, b);
        }
        case 4: {
            int fn = (int)c[p + 2], n = (int)c[p + 3]; int q = p + 4;
            if (fn == 20 && n == 3) { // lazy if
                int q1 = q + (int)c[q + 1], q2 = q1 + (int)c[q1 + 1];
                double t = evalAt(c, q, vars); if (std::isnan(t)) return NaN();
                return truth(t) ? evalAt(c, q1, vars) : evalAt(c, q2, vars);
            }
            double args[16]; int m = n < 16 ? n : 16;
            for (int i = 0; i < n; i++) { double v = evalAt(c, q, vars); if (i < 16) args[i] = v; q += (int)c[q + 1]; }
            if (fn < 0) return NaN();
            return callFn(fn, args, m);
        }
        case 5: {
            bool hasElse = c[p + 2] != 0; int pc = p + 3, pt = pc + (int)c[pc + 1], pe = pt + (int)c[pt + 1];
            double t = evalAt(c, pc, vars); if (std::isnan(t)) return NaN();
            return truth(t) ? evalAt(c, pt, vars) : hasElse ? evalAt(c, pe, vars) : NaN();
        }
    }
    return NaN();
}

double ExprTree::eval(const double* vars) const {
    if (code.empty()) return NaN();
    return evalAt(code.data(), 0, vars);
}

} // namespace ed
