// EastDynamics native core - track centreline, path-following driver and NMPC cost (ports of Track.cs, Driver.cs, Nmpc.cs).
#pragma once
#include "model.hpp"

namespace ed {

struct Track {
    std::vector<double> S, X, Y, Psi, K; int N = 0; double Length = 0; bool Closed = true;
    double Wrap(double s) const { if (!Closed) return clamp(s, 0, Length); s = Fmod(s, Length); return s < 0 ? s + Length : s; }
    double At(const std::vector<double>& a, double s) const {
        s = Wrap(s); double f = s / (Length / (Closed ? N : N - 1)); int i = (int)std::floor(f); double t = f - i;
        if (Closed) { int j = (i + 1) % N; i %= N; return a[i] + (a[j] - a[i]) * t; }
        if (i >= N - 1) return a[N - 1];
        return a[i] + (a[i + 1] - a[i]) * t;
    }
    double KAt(double s) const { return At(K, s); }
    double XAt(double s) const { return At(X, s); }
    double YAt(double s) const { return At(Y, s); }
    double PsiAt(double s) const {
        s = Wrap(s); double f = s / (Length / (Closed ? N : N - 1)); int i = (int)std::floor(f) % N; double t = f - std::floor(f);
        int j = Closed ? (i + 1) % N : (i + 1 < N - 1 ? i + 1 : N - 1);
        double a = Psi[i], b = Psi[j]; while (b - a > PI) b -= 2 * PI; while (b - a < -PI) b += 2 * PI;
        return a + (b - a) * t;
    }
    void Project(double x, double y, double sGuess, double window, double& s, double& n) const {
        double best = 1.7976931348623157e308; s = sGuess; double step = Length / (Closed ? N : N - 1);
        int k0 = (int)std::nearbyint((sGuess - window) / step), k1 = (int)std::nearbyint((sGuess + window) / step);
        for (int k = k0; k <= k1; k++) {
            double sk = Wrap(k * step), dx = x - XAt(sk), dy = y - YAt(sk), d = dx * dx + dy * dy;
            if (d < best) { best = d; s = sk; }
        }
        double psi = PsiAt(s), ddx = x - XAt(s), ddy = y - YAt(s);
        double along = ddx * Cos(psi) + ddy * Sin(psi); s = Wrap(s + along);
        psi = PsiAt(s); ddx = x - XAt(s); ddy = y - YAt(s);
        n = -ddx * Sin(psi) + ddy * Cos(psi);
    }
};

struct DriverState { double sGuess, yawInt, rackPrev, speedInt, CurS, CurN, HeadingErr; };

struct Driver {
    const Model* m = nullptr; const Track* path = nullptr;
    std::vector<double> vRef, aRef, localScale; double speedScale = 1;
    double previewTime = 0.35, lateralGain = 1, headingGain = 1, speedGain = 2, yawRateGain = 0.05;
    double wheelbase = 0;
    int Idx(double s) const { int i = (int)std::floor(path->Wrap(s) / path->Length * path->N); return i < 0 ? 0 : i > path->N - 1 ? path->N - 1 : i; }
    double VRefAt(double s) const { int i = Idx(s); return vRef[i] * localScale[i] * speedScale; }
    double ARefAt(double s) const { int i = Idx(s); return aRef[i] * (localScale[i] * speedScale) * (localScale[i] * speedScale); }
    ed_controls Update(DriverState& st, const double* x, double dt) const;
};

struct NmpcParams {
    double horizon, predDt, blockLen; int nb; double tol;
    double WTrack, WBand, WSlip, WSmooth, WOver, WUnder, WTerm, OverMargin, UnderMargin, SlipLimit, SteerCorr;
};

double nmpcCost(const Driver& drv, const NmpcParams& p, const double* bLo, const double* bHi, int nBand,
                const double* x0, const DriverState& d0, const double* zz, int nz);

} // namespace ed
