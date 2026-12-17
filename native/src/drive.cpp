// EastDynamics native core - path-following driver (PathDriver.Update) and the NMPC predicted cost (NmpcController.Cost).
#include "drive.hpp"

namespace ed {

ed_controls Driver::Update(DriverState& st, const double* x, double dt) const {
    const Model& M = *m;
    double u = mx(0.5, x[S::U]);
    double s, n; path->Project(x[S::X], x[S::Y], st.sGuess, 8 + u * 0.2, s, n);
    st.sGuess = s; st.CurS = s; st.CurN = n;
    double psiP = path->PsiAt(s); double e = x[S::Psi] - psiP; while (e > PI) e -= 2 * PI; while (e < -PI) e += 2 * PI; st.HeadingErr = e;
    double Lp = mx(2.5, previewTime * u);
    double eV = e + Atan2(x[S::V], u);
    // curvature feed-forward over the near part of the preview (0.05 .. 0.55 Lp): enough lead for the car's response without
    // averaging away (and cutting) the bends of a slalom
    double kff = 0; for (int i = 0; i < 5; i++) kff += path->KAt(s + Lp * (0.05 + 0.125 * i)); kff /= 5;
    double nPred = n + headingGain * Lp * Sin(eV);
    double kCmd = kff - lateralGain * 2 * nPred / (Lp * Lp);
    double rRef = u * kCmd;
    double delta = Atan(wheelbase * kCmd);
    st.yawInt += (rRef - x[S::R]) * dt; st.yawInt = clamp(st.yawInt, -0.6, 0.6);
    delta += yawRateGain * (rRef - x[S::R]) + 0.8 * st.yawInt;
    double rack = M.RackFor(delta);
    double maxRate = 400 * dt; rack = clamp(rack, st.rackPrev - maxRate, st.rackPrev + maxRate);
    double lim = M.RackCommandLimit(), rate = std::fabs(rack) < lim ? (rack - st.rackPrev) / mx(1e-6, dt) : 0; st.rackPrev = rack;
    ed_controls c{}; c.Rack = clamp(rack, -lim, lim); c.RackRate = rate;
    double vr = VRefAt(s + u * 0.15), ar = ARefAt(s + u * 0.15);
    double err = vr - x[S::U]; st.speedInt = clamp(st.speedInt + err * dt, -2, 2);
    double aCmd = ar + speedGain * err + 0.5 * st.speedInt;
    double drag = 0.5 * M.VehAeroRho * u * u * M.AeroNominal.CdA, rr = M.RollingResistance * M.M * G;
    double Freq = M.M * aCmd + drag + rr;
    if (Freq >= 0) {
        double Fmax = 0; for (int i = 0; i < 4; i++) Fmax += M.MaxWheelTorque(i, x[S::Om + i]) / M.Rw[i];
        Fmax = mn(Fmax, M.pt.powerLimitKw * 1000 * M.pt.efficiency / u);
        c.Throttle = Fmax > 1 ? clamp(Freq / Fmax, 0, 1) : 0;
    } else {
        double Bmax = 0; for (int i = 0; i < 4; i++) Bmax += M.TbMax[i] / M.Rw[i];
        c.Brake = clamp(-Freq / Bmax, 0, 1);
    }
    return c;
}

static inline double C1(double v) { return v < -1 ? -1 : v > 1 ? 1 : v; }

static void band(const Driver& d, const NmpcParams& p, const double* bLo, const double* bHi, int L, double s, double& lo, double& hi) {
    if (!bLo || L <= 0) { lo = -p.tol; hi = p.tol; return; }
    double f = d.path->Wrap(s) / d.path->Length * L; int i = (((int)f % L) + L) % L; int k = (i + 1) % L; double t = f - std::floor(f);
    lo = bLo[i] * (1 - t) + bLo[k] * t; hi = bHi[i] * (1 - t) + bHi[k] * t;
}

double nmpcCost(const Driver& drv, const NmpcParams& p, const double* bLo, const double* bHi, int nBand,
                const double* x0, const DriverState& d0, const double* zz, int nz) {
    const Model& m = *drv.m;
    double x[S::N]; for (int i = 0; i < S::N; i++) x[i] = x0[i];
    DriverState st = d0; double distance = 0;
    int steps = (int)std::nearbyint(p.horizon / p.predDt), per = (int)std::nearbyint(p.blockLen / p.predDt); if (per < 1) per = 1;
    double sPrev = st.CurS, prog = 0, pen = 0, slip = 0, spd = 0, trk = 0; int samples = 0;
    double L = drv.path->Length;
    for (int k = 0; k < steps; k++) {
        int b = k / per; if (b > p.nb - 1) b = p.nb - 1;
        ed_controls c = drv.Update(st, x, p.predDt);
        double zr = C1(zz[2 * b]), zu = C1(zz[2 * b + 1]);
        c.Rack = clamp(c.Rack + p.SteerCorr * m.MaxRack * zr, -m.RackCommandLimit(), m.RackCommandLimit());
        double uu = c.Throttle - c.Brake + zu; c.Throttle = mx(0, mn(1, uu)); c.Brake = mx(0, mn(1, -uu));
        rk4Step(m, nullptr, p.predDt, x, c, distance);
        if (!finite(x[S::U]) || !finite(x[S::V])) return 1e6;
        double ds = st.CurS - sPrev; if (ds < -L / 2) ds += L; if (ds > L / 2) ds -= L;
        prog += mx(0, ds); sPrev = st.CurS;
        if (k % 4 == 3) {
            samples++; double lo, hi; band(drv, p, bLo, bHi, nBand, st.CurS, lo, hi);
            double over = mx(0, mx(st.CurN - hi, lo - st.CurN)); pen += over * over; trk += st.CurN * st.CurN;
            double ar = std::fabs(Atan2(x[S::V] + m.XRear * x[S::R], mx(1, x[S::U]))) - p.SlipLimit; if (ar > 0) slip += ar * ar;
            double vp = drv.VRefAt(st.CurS), ov = x[S::U] - (1 + p.OverMargin) * vp, un = (1 - p.UnderMargin) * vp - x[S::U];
            if (ov > 0) spd += p.WOver * ov * ov; if (un > 0) spd += p.WUnder * un * un;
        }
    }
    if (samples < 1) samples = 1;
    double sm = 0; for (int b = 1; b < p.nb; b++) { double a = zz[2 * b] - zz[2 * b - 2], c2 = zz[2 * b + 1] - zz[2 * b - 1]; sm += a * a + c2 * c2; }
    double box = 0; for (int i = 0; i < nz; i++) { double e = std::fabs(zz[i]) - 1; if (e > 0) box += e * e; }
    double vEx = mx(0, x[S::U] - drv.VRefAt(st.CurS));
    return -prog + (p.WBand * pen + p.WSlip * slip + spd + p.WTrack * trk) / samples + p.WSmooth * sm + 50 * box + p.WTerm * vEx * vEx;
}

} // namespace ed
