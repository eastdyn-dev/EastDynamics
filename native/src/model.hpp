// EastDynamics native core - the 15-DOF vehicle model (port of Dynamics/VehicleModel.cs and its sub-models).
#pragma once
#include "num.hpp"
#include "expr.hpp"
#include "tyre.hpp"
#include "../include/edcore.h"
#include <string>
#include <vector>

namespace ed {

// State indices (S in VehicleModel.cs).
namespace S {
constexpr int X = 0, Y = 1, Psi = 2, U = 3, V = 4, R = 5, Z = 6, W = 7, Phi = 8, P = 9, Theta = 10, Q = 11;
constexpr int ZW = 12, ZWd = 16, Om = 20, Alpha = 24, Energy = 28, Rack = 29, RackV = 30;
constexpr int Tb = 31, Tw = 35, TwD = 36, TvI = 37, Sw = 38, SwD = 39, N = 40;
}

// Packed ModelOut layout (NativeCore.UnpackOut mirrors it).
namespace O {
constexpr int Ax = 0, Ay = 1, Beta = 2, Drag = 3, Down = 4, PowerMech = 5, PowerElec = 6, LltdFront = 7, YawMoment = 8, FxTotal = 9, FyTotal = 10;
constexpr int FrontRH = 11, RearRH = 12, ClA = 13, CdA = 14, AeroFront = 15;
constexpr int Fz = 16, Fx = 20, Fy = 24, Mz = 28, Alpha = 32, Kappa = 36, Camber = 40, Steer = 44;
constexpr int Travel = 48, TravelRate = 52, Jack = 56, SuspForce = 60, DriveT = 64, BrakeT = 68;
constexpr int FxBody = 72, FyBody = 76, ElemLen = 80, ElemVel = 84, ElemForce = 88, DamperForce = 92, RockerTheta = 96;
constexpr int Rack = 100, RackForce = 101, SteeringTorque = 102;
constexpr int CompSteer = 103, CompCamber = 107, RoadMu = 111, Grade = 115, Bank = 116, TvDelta = 117, YawRateRef = 118, AssistTorque = 119, PressureF = 120, PressureR = 121;
constexpr int SideForce = 122, AeroYawMoment = 123, AeroRollMoment = 124, BrakePower = 125, N = 129;
}

struct CornerTable {
    bool left = false, steered = false;
    int nz = 0, nr = 0;
    double rackStep = 1;
    Grid Z, Rack;
    std::vector<double> Nx, Ny, Nz, CpX, CpY, CpZ, dCpX, dCpY, dWcX;
    struct W { int i00, i01, i10, i11; double a00, a01, a10, a11; };
    W weights(double zmm, double rack) const {
        int iz = nz > 1 ? Z.find(zmm) : 0; int ir = nr > 1 ? Rack.find(rack) : 0;
        double tz = nz > 1 ? (zmm - Z[iz]) / (Z[iz + 1] - Z[iz]) : 0, tr = nr > 1 ? (rack - Rack[ir]) / (Rack[ir + 1] - Rack[ir]) : 0;
        tr = tr < 0 ? 0 : tr > 1 ? 1 : tr;
        int iz1 = nz > 1 ? iz + 1 : iz, ir1 = nr > 1 ? ir + 1 : ir;
        return W{iz * nr + ir, iz * nr + ir1, iz1 * nr + ir, iz1 * nr + ir1, (1 - tz) * (1 - tr), (1 - tz) * tr, tz * (1 - tr), tz * tr};
    }
    static double E(const std::vector<double>& a, const W& w) { return a[w.i00] * w.a00 + a[w.i01] * w.a01 + a[w.i10] * w.a10 + a[w.i11] * w.a11; }
    double dRack(const std::vector<double>& a, const W& w) const {
        if (nr < 2) return 0; double tz = w.a10 + w.a11;
        return ((a[w.i01] - a[w.i00]) * (1 - tz) + (a[w.i11] - a[w.i10]) * tz) / rackStep;
    }
};

struct Rocker {
    bool present = false, corner = false;
    Grid tableZ; std::vector<double> theta[2];
    Vec3 pivFor[2], axis[2], hev[2], rol[2];
    // ThetaFast and DThetaDzFast share the table cell: one search gives both.
    void thetaAndSlope(int side, double z, double& th, double& dth) const {
        int n = tableZ.n();
        if (n == 1) { th = theta[side][0]; dth = 0; return; }
        int i = tableZ.find(z); double t = (z - tableZ[i]) / (tableZ[i + 1] - tableZ[i]);
        th = theta[side][i] + (theta[side][i + 1] - theta[side][i]) * t;
        dth = (theta[side][i + 1] - theta[side][i]) / (tableZ[i + 1] - tableZ[i]);
    }
    Vec3 rotatePoint(int side, const Vec3& p0, double th) const { return pivFor[side] + rodrigues(p0 - pivFor[side], axis[side], th); }
    // Rodrigues with the angle's cosine and sine already known.
    Vec3 rotatePointCS(int side, const Vec3& p0, double c, double s) const {
        Vec3 v = p0 - pivFor[side]; const Vec3& k = axis[side];
        return pivFor[side] + (v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c)));
    }
    Vec3 dPointDTheta(int side, const Vec3& posed) const { return cross(axis[side], posed - pivFor[side]); }
};

struct Damper {
    double lsb = 3000, hsb = 1200, kb = 0.05, lsr = 4500, hsr = 1800, kr = 0.05;
    Curve table;
    double force(double v) const {
        if (table.n() >= 2) return table.linExtrap(v);
        if (v >= 0) return v <= kr ? lsr * v : lsr * kr + hsr * (v - kr);
        double a = -v; double f = a <= kb ? lsb * a : lsb * kb + hsb * (a - kb);
        return -f;
    }
};

struct SpringCurve {
    bool linear = true; double k0 = 0;
    std::vector<double> xs, fs;
    double force(double xMm) const {
        if (linear) return k0 * xMm;
        int n = (int)xs.size();
        if (xMm <= xs[0]) return fs[0] + (xMm - xs[0]) * (fs[1] - fs[0]) / (xs[1] - xs[0]);
        if (xMm >= xs[n - 1]) return fs[n - 1] + (xMm - xs[n - 1]) * (fs[n - 1] - fs[n - 2]) / (xs[n - 1] - xs[n - 2]);
        double t = (xMm - xs[0]) / (xs[1] - xs[0]); int i = (int)t; double f = t - i;
        return fs[i] + f * (fs[i + 1] - fs[i]);
    }
};

struct AxleSprings {
    double arbWheelRate = 0, bumpStopTravel = 35, droopLimit = -45, bumpStopRate = 400;
    Damper heave, roll, corner;
    ParamSource bumpSrc; double reboundRate = 2000;
};

// The road under the car (RoadEnv.Pack).
struct Env { bool active = false; double grade = 0, bank = 0, heading = 0, mu[4] = {1, 1, 1, 1}; bool windSet = false; double windX = 0, windY = 0; };
inline bool unpackEnv(const double* e, Env& o) {
    if (!e || e[0] == 0) return false;
    o.active = true; o.grade = e[1]; o.bank = e[2]; o.heading = e[3]; for (int i = 0; i < 4; i++) o.mu[i] = e[4 + i]; o.windSet = e[8] != 0; o.windX = e[9]; o.windY = e[10];
    return true;
}

struct AeroCoeffs { double ClA = 0, CdA = 0, FrontShare = 0.5; };

struct AeroModel {
    bool live = false, useMap = false;
    double F0 = 0, R0 = 0, FMin = 0, FMax = 0, RMin = 0, RMax = 0, YawMax = 0;
    bool UseF = false, UseR = false, UseF2 = false, UseR2 = false, UseFR = false, UseYaw = false;
    std::vector<double> CFront, CRear, CDrag;
    AeroCoeffs base;                    // fixed / package coefficients when there is no map
    bool sourcesActive = false;
    ParamSource clA, cdA, bal;
    double refSpeedKmh = 60, clAScale = 1, cdAScale = 1, balShift = 0;
    AeroCoeffs mapEval(double f, double r, double yaw) const;
    AeroCoeffs at(double frontRh, double rearRh, double yawDeg, double speedMs) const;
};

// Vehicle model depth (record 13): aero side loads, frame twist, brake hydraulics and thermal, relaxation, assist,
// torque vectoring, differential type, compliance steer / camber and element friction.
struct Depth {
    double XCop = 0; bool AeroSideOn = false;
    bool TwistOn = false; double TwK = 0, TwC = 0, TwShare = 0.5;
    bool BrakeHyd = false; double PedalMax = 0, PedalRatio = 4, BalanceBarFront = 0.58, McFrontMm = 15.875, McRearMm = 17.78, KneeBar = 0, Slope = 0.5, BrakeKF = 0, BrakeKR = 0;
    bool BrakeThermal = false; double CoolPerSpeed = 0, DiscCp = 480, AmbientC = 25, InitialDiscC = 80; bool RelaxSourced = false, AssistOn = false; double AssistGain = 0, SwInertia = 0.04;
    bool TvOn = false; double TvKp = 0, TvKi = 0, TvMaxDelta = 0, TvUs = 0, TvMu = 1.5, TvFrontShare = 0.5; int Diff = 0; double ViscousCoupling = 15, SpoolCoupling = 400; bool CompOn = false; double MaxLineBar = 70;
    double DiscM[4] = {0.55, 0.55, 0.55, 0.55}, DiscCool[4] = {};
    double SteerPerFy[2] = {}, ToePerFx[2] = {}, SteerPerMz[2] = {}, CamberPerFy[2] = {}, ElemFric[2] = {}, FricV[2] = {0.005, 0.005};
    ParamSource relaxSrc, padMu, assistSrc, sideSrc, yawSrc, rollSrc;
    Curve steerFor; // rack (mm) -> mean front road-wheel steer (rad)
};

struct Powertrain {
    double ratio = 13.46, efficiency = 0.95, powerLimitKw = 80, rpmLimit = 18958, kt = 2.03, windingR = 0.126, inverterLoss = 0.02;
    int motors = 2; bool singleDiff = false, motorDragInSolve = true;
    // limited-slip differential (Open Car Dynamics drivetrain_rwd_lsd): preload (N m), lock ratios drive / coast
    bool lsdOn = false; double lsdPreload = 0, lsdLockDrive = 0, lsdLockCoast = 0;
    Curve torque, rotLoss, spinLoss, env; bool hasEnv = false;
};

struct Model {
    // mass and geometry
    double M = 0, Ms = 0, Ixx = 0, Iyy = 0, Izz = 0, Hs = 0;
    double Mw[4] = {}, Xc[4] = {}, Yc[4] = {}, Kt[4] = {}, Ct[4] = {}, Delta0[4] = {}, Rw[4] = {}, Fz0[4] = {}, Iw[4] = {};
    double WcZ0[4] = {}, CpX0[4] = {}, CpY0[4] = {}, TbMax[4] = {}, TanAlphaRef[4] = {};
    bool Driven[4] = {};
    int nDriven = 0;
    double XFront = 0, XRear = 0, ZCop = 0;
    double L0[2][2] = {}, Preload[2][2] = {};
    double TbTotal = 0; bool BiasSourced = false; bool HubDrive = false;
    double RelaxLen = 0, VMinSlip = 3, VMinLat = 1;
    double Rho = 1.2, WindX = 0, WindY = 0;
    bool CondOn = false; double PowerScalePct = 100, PowerV1Kmh = 0, PowerV2Kmh = 0, PowerAtV2Pct = 100;
    bool RackDof = false; double RackMass = 1, RackK = 0, RackC = 0, RackFric = 0, RackRp = 0.014, RackStopK = 0, RackStopC = 0, RackCmdLimit = 0, MaxRack = 0;
    double KappaTc = 0.12, KappaAbs = 0.12; bool TcOn = true, AbsOn = true, TcEllipse = true; double EllN = 2;
    AeroCoeffs AeroNominal; bool AeroLive = false; double AeroRefFront = 0, AeroRefRear = 0;
    double CgX = 0, CgY = 0, CgZ = 0, AeroRearFraction = 0.5;
    double RollingResistance = 0, BiasFront = 0.6, VehAeroRho = 1.2;
    Powertrain pt;
    ParamSource bias;
    AxleSprings springs[2];
    SpringCurve springCurves[2][3];
    CornerTable corner[4];
    Rocker rockers[2];
    Tyre tyre[4];
    AeroModel aero;
    Curve rackFor; // x = steer (increasing), y = rack (RackSteerRev / RackGridRev)
    Depth dp;

    double RackCommandLimit() const { return RackDof ? RackCmdLimit : MaxRack; }
    double RackFor(double steerRad) const { return rackFor.empty() ? 0 : rackFor.linExtrap(steerRad); }
    double MotorRpm(double omegaWheel) const { return std::fabs(omegaWheel) * pt.ratio * 60 / (2 * PI); }
    double MaxTorqueAt(double rpm) const { return rpm >= pt.rpmLimit ? 0 : pt.torque.lin(rpm); }
    double IronLoss(double rpm) const;
    double DragTorque(double rpm) const;
    double MotorDragHub(int i, double omegaWheel) const;
    double MaxWheelTorque(int i, double omega) const;
    void ApplyLsd(double* Tdrive, const double* x) const;
    double PowerFactor(double speedKmh) const;
    double BiasAt(double speedMs) const;
    double ElectricalPower(double pmech, const double* x) const;

    void ElementGeom(int a, double sLmm, double sRmm, double len[2], double dLds[2][2], double& thL, double& thR) const;
    double Fz0Sprung(int i) const { return Fz0[i] - Mw[i] * G; }
    static double Stops(const AxleSprings& sp, double smm);
    void AxleForces(int a, double sL, double sR, double vL, double vR, double* Q, double* o) const;
    void Derivative(const double* x, const ed_controls& c, double* dx, double* o, double r0, double r1, double r2, double r3, const Env* env = nullptr) const;
    void TyreF(int i, bool left, double kappa, double alpha, double camber, double fz, double mu, double& fx, double& fy, double& mz) const;
    void LinePressures(double pedalN, double& pf, double& pr) const;

    bool finish(std::string& err);
};

struct Road {
    std::vector<double> zl, zr; double dx = 0.02, len = 10;
    double height(bool left, double s) const {
        s = Fmod(s, len); if (s < 0) s += len; double f = s / dx; int i = (int)f; double t = f - i; const auto& a = left ? zl : zr;
        if (i + 1 >= (int)a.size()) return a[a.size() - 1];
        return a[i] + (a[i + 1] - a[i]) * t;
    }
};

// Simulator.Step / Outputs.
void road4(const Model& m, const Road* road, double dist, double r[4]);
void rk4Step(const Model& m, const Road* road, double dt, double* x, const ed_controls& c, double& distance);
// method: 0 RK4, 1 RK2 (Heun), 2 Euler, 3 Adams-Bashforth 2, 4 Adams-Bashforth-Moulton 2; hist: flag + previous derivative (or null)
void stepM(const Model& m, const Road* road, const Env* env, int method, double* hist, double dt, double* x, const ed_controls& c, double& distance);
void outputs(const Model& m, const Road* road, double distance, const double* x, const ed_controls& c, double* out, const Env* env = nullptr);

bool parseModel(Model& m, const double* blob, int n, std::string& err);

} // namespace ed
