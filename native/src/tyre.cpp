// EastDynamics native core - PAC2002 tyre; port of Tyres/Pac2002.cs (Fy0, Mz0, Fx0 and the four combined-slip methods).
//
// Speed: everything that depends only on the load and inclination (Fz0, dfz, peak friction, cornering and slip stiffness,
// shifts, the Mz trail / residual terms) is computed once per call in a TyreLoad, and the closed forms
// sin(2 atan z) = 2z / (1 + z^2) and cos(atan z) = 1 / sqrt(1 + z^2) replace two transcendentals each. The results agree
// with the managed Pac2002 to rounding (about 1e-15 relative), checked by tests/NativeTests.cs.
#include "tyre.hpp"
#include <cmath>

namespace ed {

int Tyre::fieldCount() {
    int n = 0;
#define ED_COUNT(name) n++;
    ED_TYRE_FIELDS(ED_COUNT)
#undef ED_COUNT
    return n;
}

bool Tyre::load(const double* v, int n) {
    if (n != fieldCount()) return false;
    int i = 0;
#define ED_LOAD(name) name = v[i++];
    ED_TYRE_FIELDS(ED_LOAD)
#undef ED_LOAD
    tanAlphaRef = Tan(AlphaRef);
    return true;
}

static inline double sin2atan(double z) { return 2 * z / (1 + z * z); }
static inline double cosatan(double z) { return 1 / std::sqrt(1 + z * z); }

// ------------------------------------------------------------------ load-dependent terms
void Tyre::prepare(double gamma, double Fz, TyreLoad& L) const {
    L.gamma = gamma; L.Fz = Fz;
    // lateral (Fy0 / Mz0)
    double Fz0 = FNOMIN * LFZO, dfz = (Fz - Fz0) / Fz0;
    L.Fz0 = Fz0; L.dfz = dfz;
    L.Cy = PCY1 * LCY;
    L.muy = (PDY1 + PDY2 * dfz) * (1 - PDY3 * gamma * gamma) * LMUY;
    L.muy0 = (PDY1 + PDY2 * dfz) * (1 - PDY3 * 0 * 0) * LMUY;
    L.Dy = L.muy * Fz;
    L.ey1 = PEY1 + PEY2 * dfz; L.ey2 = PEY3 + PEY4 * gamma;
    L.Kya = PKY1 * Fz0 * sin2atan(Fz / (PKY2 * Fz0 + 1e-9)) * (1 - PKY3 * std::fabs(gamma)) * LKY;
    L.By = L.Kya / (L.Cy * L.Dy + 1e-9);
    L.Shy = (PHY1 + PHY2 * dfz) * LHY + PHY3 * gamma * LKYG;
    L.Svy = Fz * ((PVY1 + PVY2 * dfz) * LVY + (PVY3 + PVY4 * dfz) * gamma * LGAY);
    // aligning moment
    double R0 = UnloadedRadius;
    L.SHt = QHZ1 + QHZ2 * dfz + (QHZ3 + QHZ4 * dfz) * gamma;
    L.Bt = (QBZ1 + QBZ2 * dfz + QBZ3 * dfz * dfz) * (1 + QBZ4 * gamma + QBZ5 * std::fabs(gamma));
    L.Ct = QCZ1 * LTR;
    L.Dt = R0 * (Fz / Fz0) * (QDZ1 + QDZ2 * dfz) * (1 + (QDZ3 + QDZ4 * gamma) * gamma) * LTR;
    L.et1 = QEZ1 + QEZ2 * dfz + QEZ3 * dfz * dfz; L.et2 = QEZ4 + QEZ5 * gamma;
    L.Br = QBZ9 * LKY / LMUY + QBZ10 * L.By * L.Cy;
    L.Dr = Fz * R0 * ((QDZ6 + QDZ7 * dfz) + (QDZ8 + QDZ9 * dfz) * gamma) * LRES;
    // longitudinal (Fx0)
    if (HasLongitudinal != 0) {
        double Fz0x = FNOMINX * LFZOX, dfzx = (Fz - Fz0x) / Fz0x;
        L.Cx = PCX1 * LCX; L.mux = (PDX1 + PDX2 * dfzx) * (1 - PDX3 * gamma * gamma) * LMUX; L.Dx = L.mux * Fz;
        double Kx = Fz * (PKX1 + PKX2 * dfzx) * Exp(PKX3 * dfzx) * LKX;
        L.Bx = Kx / (L.Cx * L.Dx + 1e-9);
        L.SHx = (PHX1 + PHX2 * dfzx) * LHX; L.SVx = Fz * (PVX1 + PVX2 * dfzx) * LVX * LMUX;
        L.ex1 = PEX1 + PEX2 * dfzx + PEX3 * dfzx * dfzx;
    } else {
        double mux = std::fabs(L.muy0) * FbMuXOverMuY * LMUX;
        L.mux = mux; L.Dx = mux * Fz; L.Cx = FbCx * LCX;
        L.Ex = mn(FbEx * LEX, 1);
        L.Bx = Tan(PI / (2 * FbCx)) / mx(1e-3, FbPeakSlipRatio) * LKX / LCX;
    }
}

double Tyre::fy(const TyreLoad& L, double alpha) const {
    double Ey = L.ey1 * (1 - L.ey2 * sgn(alpha)) * LEY;
    if (Ey > 1.0) Ey = 1.0;
    double ay = alpha + L.Shy, Ba = L.By * ay;
    return L.Dy * Sin(L.Cy * Atan(Ba - Ey * (Ba - Atan(Ba)))) + L.Svy;
}

double Tyre::fx0(const TyreLoad& L, double kappa) const {
    if (HasLongitudinal != 0) {
        double kx = kappa + L.SHx;
        double Ex = L.ex1 * (1 - PEX4 * sgn(kx)) * LEX; if (Ex > 1) Ex = 1;
        double b = L.Bx * kx;
        return L.Dx * Sin(L.Cx * Atan(b - Ex * (b - Atan(b)))) + L.SVx;
    }
    double b = L.Bx * kappa;
    return L.Dx * Sin(L.Cx * Atan(b - L.Ex * (b - Atan(b))));
}

double Tyre::mz(const TyreLoad& L, double alpha, double fy0) const {
    double alphat = alpha + L.SHt;
    double Et = L.et1 * (1 + L.et2 * (2 / PI) * Atan(L.Bt * L.Ct * alphat));
    if (Et > 1) Et = 1;
    double trail = L.Dt * Cos(L.Ct * Atan(L.Bt * alphat - Et * (L.Bt * alphat - Atan(L.Bt * alphat)))) * Cos(alpha);
    double alphar = alpha + L.Shy;
    double Mzr = L.Dr * cosatan(L.Br * alphar);
    return -trail * fy0 + Mzr;
}

double Tyre::MuX(const TyreLoad& L) const {
    if (HasLongitudinal == 0) return std::fabs(L.muy0) * FbMuXOverMuY * LMUX;
    return std::fabs(L.mux);
}

static inline double powN(double x, double n) { return n == 2 ? x * x : Pow(x, n); }
static inline double rootN(double x, double n) { return n == 2 ? std::sqrt(x) : Pow(x, 1 / n); }
static inline double leftShare(double r, double n) { r = mn(1, std::fabs(r)); return rootN(mx(0, 1 - powN(r, n)), n); }

void Tyre::Combined(double kappa, double alpha, double gamma, double Fz, double& Fx, double& Fy, double& Mz) const {
    if (Fz <= 0) { Fx = Fy = Mz = 0; return; }
    TyreLoad L; prepare(gamma, Fz, L);
    double n = mx(1.0, EllipseN);
    switch ((int)Method) {
        case M_INDEPENDENT: {
            double fy0 = fy(L, alpha);
            Fx = fxPure(L, kappa) * GripScale; Fy = fy0 * GripScale; Mz = mz(L, alpha, fy0); return;
        }
        case M_ELLIPSE_FORCE: {
            double fx = fxPure(L, kappa), fy0 = fy(L, alpha);
            double dx = mx(1e-6, MuX(L) * Fz), dy = mx(1e-6, std::fabs(L.muy) * Fz);
            double r = rootN(powN(std::fabs(fx) / dx, n) + powN(std::fabs(fy0) / dy, n), n), sc = r > 1 ? 1 / r : 1;
            Fx = fx * sc * GripScale; Fy = fy0 * sc * GripScale; Mz = mz(L, alpha, fy0) * sc; return;
        }
        case M_MF: {
            double fx0v = fxPure(L, kappa), fy0 = fy(L, alpha);
            double fxc, fyc, mzf;
            if (HasCombinedX != 0) {
                double dfzx = (Fz - FNOMINX * LFZOX) / (FNOMINX * LFZOX), kf = SignX * kappa;
                double Bxa = RBX1 * cosatan(RBX2 * kf) * LXAL, Cxa = RCX1, Exa = mn(1, REX1 + REX2 * dfzx), SHxa = RHX1, as_ = alpha + SHxa;
                double Gxa = Cos(Cxa * Atan(Bxa * as_ - Exa * (Bxa * as_ - Atan(Bxa * as_)))) / Cos(Cxa * Atan(Bxa * SHxa - Exa * (Bxa * SHxa - Atan(Bxa * SHxa))));
                fxc = mx(0, Gxa) * fx0v;
            } else fxc = fx0v * leftShare(fy0 / mx(1e-6, std::fabs(L.muy) * Fz), n);
            if (HasCombinedY != 0) {
                double dfz = L.dfz, kf = SignX * kappa;
                double Byk = RBY1 * cosatan(RBY2 * (alpha - RBY3)) * LYKA, Cyk = RCY1, Eyk = mn(1, REY1 + REY2 * dfz), SHyk = RHY1 + RHY2 * dfz, ks = kf + SHyk;
                double Gyk = Cos(Cyk * Atan(Byk * ks - Eyk * (Byk * ks - Atan(Byk * ks)))) / Cos(Cyk * Atan(Byk * SHyk - Eyk * (Byk * SHyk - Atan(Byk * SHyk))));
                double DVyk = L.muy * Fz * (RVY1 + RVY2 * dfz + RVY3 * gamma) * cosatan(RVY4 * alpha);
                double SVyk = DVyk * Sin(RVY5 * Atan(RVY6 * kf)) * LVYKA;
                fyc = mx(0, Gyk) * fy0 + SVyk; mzf = std::fabs(Gyk);
            } else { double l = leftShare(fxc / mx(1e-6, MuX(L) * Fz), n); fyc = fy0 * l; mzf = l; }
            Fx = fxc * GripScale; Fy = fyc * GripScale; Mz = mz(L, alpha, fy0) * mzf; return;
        }
        default: {
            // friction ellipse in normalised slip, slips measured from the zero-force slips
            double a0 = 0, k0 = 0;
            {   // AlphaZero: one Newton step from zero on the pure lateral force
                double k = L.Kya;
                if (!(std::fabs(k) < 1e-6)) { double a = -fy(L, 0) / k; a -= fy(L, a) / k; a0 = std::fabs(a) < 0.2 ? a : 0; }
            }
            {   // KappaZero: the same on the pure longitudinal force, with the numerical slip stiffness
                double h = 1e-4, k = (fxPure(L, h) - fxPure(L, -h)) / (2 * h);
                if (!(std::fabs(k) < 1e-6)) { double x = -fxPure(L, 0) / k; x -= fxPure(L, x) / k; k0 = std::fabs(x) < 0.1 ? x : 0; }
            }
            double kp = KappaRef;
            double ks = kappa - k0, as_ = alpha - a0;
            double sx = std::fabs(ks) / kp, sy = std::fabs(Tan(as_)) / tanAlphaRef;
            if (sx < 1e-12 || sy < 1e-12) { double fy0 = fy(L, alpha); Fx = fxPure(L, kappa) * GripScale; Fy = fy0 * GripScale; Mz = mz(L, alpha, fy0); return; }
            double rho = rootN(powN(sx, n) + powN(sy, n), n);
            double kEq = k0 + sgn(ks) * rho * kp;
            double aEq = a0 + sgn(as_) * Atan(rho * tanAlphaRef);
            double wx = sx / rho, wy = sy / rho;
            double fyEq = fy(L, aEq);
            Fx = fxPure(L, kEq) * wx * GripScale;
            Fy = fyEq * wy * GripScale;
            Mz = mz(L, aEq, fyEq) * wy;
            return;
        }
    }
}

void Tyre::VehicleForces(bool left, double kappa, double alphaIso, double camberVeh, double Fz, double& fx, double& fy_, double& mz_) const {
    double gTir = -CamberT * camberVeh;
    double a = left ? -alphaIso : alphaIso;
    double Fx, Fy, Mz; Combined(kappa, a, gTir, Fz, Fx, Fy, Mz);
    fx = Fx; fy_ = SignC * Fy; mz_ = SignC * Mz;
    if (left) { fy_ = -fy_; mz_ = -mz_; }
}

} // namespace ed
