// EastDynamics native core - PAC2002 tyre (port of Tyres/Pac2002.cs: Fy0, Mz0, Fx0, the four combined-slip methods).
// The coefficient list is sent by Pac2002.NativeCoefficients() in the order of ED_TYRE_FIELDS.
#pragma once
#include "num.hpp"

#define ED_TYRE_FIELDS(X) \
    X(LFZO) X(LFZOX) X(LCX) X(LMUX) X(LEX) X(LKX) X(LHX) X(LVX) X(LXAL) X(LCY) X(LMUY) X(LEY) X(LKY) X(LHY) X(LVY) X(LGAY) X(LKYG) X(LTR) X(LRES) X(LYKA) X(LVYKA) \
    X(PCY1) X(PDY1) X(PDY2) X(PDY3) X(PEY1) X(PEY2) X(PEY3) X(PEY4) X(PKY1) X(PKY2) X(PKY3) X(PHY1) X(PHY2) X(PHY3) X(PVY1) X(PVY2) X(PVY3) X(PVY4) \
    X(QBZ1) X(QBZ2) X(QBZ3) X(QBZ4) X(QBZ5) X(QBZ9) X(QBZ10) X(QCZ1) X(QDZ1) X(QDZ2) X(QDZ3) X(QDZ4) X(QDZ6) X(QDZ7) X(QDZ8) X(QDZ9) \
    X(QEZ1) X(QEZ2) X(QEZ3) X(QEZ4) X(QEZ5) X(QHZ1) X(QHZ2) X(QHZ3) X(QHZ4) \
    X(PCX1) X(PDX1) X(PDX2) X(PDX3) X(PEX1) X(PEX2) X(PEX3) X(PEX4) X(PKX1) X(PKX2) X(PKX3) X(PHX1) X(PHX2) X(PVX1) X(PVX2) \
    X(RBX1) X(RBX2) X(RCX1) X(REX1) X(REX2) X(RHX1) X(RBY1) X(RBY2) X(RBY3) X(RCY1) X(REY1) X(REY2) X(RHY1) X(RHY2) \
    X(RVY1) X(RVY2) X(RVY3) X(RVY4) X(RVY5) X(RVY6) \
    X(FNOMIN) X(FNOMINX) X(UnloadedRadius) \
    X(HasLongitudinal) X(HasCombinedX) X(HasCombinedY) \
    X(FbMuXOverMuY) X(FbPeakSlipRatio) X(FbCx) X(FbEx) \
    X(Method) X(EllipseN) X(SignX) X(SignC) X(CamberT) X(GripScale) X(AlphaRef) X(KappaRef)

namespace ed {

// Terms of the PAC2002 equations that depend only on the load and the inclination.
struct TyreLoad {
    double gamma, Fz, Fz0, dfz, Cy, muy, muy0, Dy, ey1, ey2, Kya, By, Shy, Svy;
    double SHt, Bt, Ct, Dt, et1, et2, Br, Dr;
    double Cx = 0, mux = 0, Dx = 0, Bx = 0, SHx = 0, SVx = 0, ex1 = 0, Ex = 0;
};

struct Tyre {
#define ED_DECL(name) double name = 0;
    ED_TYRE_FIELDS(ED_DECL)
#undef ED_DECL
    static int fieldCount();
    bool load(const double* v, int n);

    // Method values (Model.CombinedSlip, already resolved by EffectiveMethod).
    enum { M_AUTO = 0, M_MF = 1, M_ELLIPSE_SLIP = 2, M_ELLIPSE_FORCE = 3, M_INDEPENDENT = 4 };

    double tanAlphaRef = 0;
    void prepare(double gamma, double Fz, TyreLoad& L) const;
    double fy(const TyreLoad& L, double alpha) const;                    // Fy0 at the prepared load
    double fx0(const TyreLoad& L, double kappa) const;                   // Fx0 at the prepared load (file convention)
    double fxPure(const TyreLoad& L, double kappa) const { return SignX > 0 ? fx0(L, kappa) : -fx0(L, -kappa); }
    double mz(const TyreLoad& L, double alpha, double fy0) const;        // Mz0 given Fy0 at the same slip
    double MuX(const TyreLoad& L) const;
    void Combined(double kappa, double alpha, double gamma, double Fz, double& Fx, double& Fy, double& Mz) const;
    void VehicleForces(bool left, double kappa, double alphaIso, double camberVeh, double Fz, double& fx, double& fy, double& mz) const;
};

} // namespace ed
