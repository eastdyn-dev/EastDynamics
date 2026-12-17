// EastDynamics native core - C interface and the reader of the packed model (written by NativeCore.cs, NativePack).
#include "../include/edcore.h"
#include "drive.hpp"
#include <cstring>
#include <cstdio>
#include <new>

namespace ed {

// Scalar record (tag 1), in this order.
#define ED_SCALARS(X) \
    X(M) X(Ms) X(Ixx) X(Iyy) X(Izz) X(Hs) X(XFront) X(XRear) X(ZCop) \
    X(L0_00) X(L0_01) X(L0_10) X(L0_11) X(Pre_00) X(Pre_01) X(Pre_10) X(Pre_11) \
    X(TbTotal) X(BiasSourced) X(HubDrive) X(RelaxLen) X(VMinSlip) X(VMinLat) X(Rho) X(WindX) X(WindY) \
    X(CondOn) X(PowerScalePct) X(PowerV1Kmh) X(PowerV2Kmh) X(PowerAtV2Pct) \
    X(RackDof) X(RackMass) X(RackK) X(RackC) X(RackFric) X(RackRp) X(RackStopK) X(RackStopC) X(RackCmdLimit) X(MaxRack) \
    X(KappaTc) X(KappaAbs) X(TcOn) X(AbsOn) X(TcEllipse) X(EllN) \
    X(AeroNomClA) X(AeroNomCdA) X(AeroNomFront) X(AeroLive) X(AeroRefFront) X(AeroRefRear) \
    X(CgX) X(CgY) X(CgZ) X(AeroRearFraction) \
    X(PtRatio) X(PtEfficiency) X(PtPowerLimitKw) X(PtMotors) X(PtSingleDiff) X(PtMotorDragInSolve) X(PtRpmLimit) X(PtKt) X(PtWindingR) X(PtInverterLoss) \
    X(RollingResistance) X(BiasFront) X(VehAeroRho)

namespace {
struct Reader {
    const double* p; int n; int i = 0; bool ok = true;
    Reader(const double* p_, int n_) : p(p_), n(n_) {}
    double d() { if (i >= n) { ok = false; return 0; } return p[i++]; }
    int k() { return (int)d(); }
    bool b() { return d() != 0; }
    std::vector<double> vec(int m) { std::vector<double> v; if (m < 0 || i + m > n) { ok = false; return v; } v.assign(p + i, p + i + m); i += m; return v; }
    Vec3 v3() { double x = d(), y = d(), z = d(); return Vec3(x, y, z); }
};

bool readCurve(Reader& r, Curve& c) { int m = r.k(); c.x = r.vec(m); c.y = r.vec(m); return r.ok; }
bool readSource(Reader& r, ParamSource& s) {
    s.mode = r.k(); s.active = r.b(); s.interp = r.k(); s.extrap = r.k(); s.inGain = r.d(); s.inOffset = r.d(); s.outGain = r.d(); s.outOffset = r.d(); s.coef = r.d();
    int n = r.k(); s.xs = r.vec(n); s.ys = r.vec(n);
    int nm = r.k(); s.M = r.vec(nm);
    int nr = r.k(); s.rows = r.vec(nr); int nz = r.k(); s.z = r.vec(nz);
    int nc = r.k(); s.expr.code = r.vec(nc);
    if (s.mode == 1 && (int)s.xs.size() < 2) s.active = false;
    if (s.mode == 4 && ((int)s.xs.size() < 2 || (int)s.rows.size() < 2 || s.z.size() != s.xs.size() * s.rows.size())) s.active = false;
    return r.ok;
}
} // namespace

bool parseModel(Model& m, const double* blob, int n, std::string& err) {
    Reader r(blob, n);
    if (r.k() != ED_ABI_VERSION) { err = "model blob version mismatch"; return false; }
    bool seen[16] = {};
    while (r.ok && r.i < n) {
        int tag = r.k(), len = r.k(); int start = r.i;
        if (len < 0 || start + len > n) { err = "truncated record"; return false; }
        Reader q(blob + start, len);
        switch (tag) {
            case 1: {
                int i = 0; double v[128];
#define ED_COUNT(name) i++;
                ED_SCALARS(ED_COUNT)
#undef ED_COUNT
                if (len != i) { err = "scalar record has " + std::to_string(len) + " values, expected " + std::to_string(i); return false; }
                for (int j = 0; j < len; j++) v[j] = q.d();
                int j = 0;
#define ED_GET(name) double name = v[j++];
                ED_SCALARS(ED_GET)
#undef ED_GET
                m.M = M; m.Ms = Ms; m.Ixx = Ixx; m.Iyy = Iyy; m.Izz = Izz; m.Hs = Hs; m.XFront = XFront; m.XRear = XRear; m.ZCop = ZCop;
                m.L0[0][0] = L0_00; m.L0[0][1] = L0_01; m.L0[1][0] = L0_10; m.L0[1][1] = L0_11;
                m.Preload[0][0] = Pre_00; m.Preload[0][1] = Pre_01; m.Preload[1][0] = Pre_10; m.Preload[1][1] = Pre_11;
                m.TbTotal = TbTotal; m.BiasSourced = BiasSourced != 0; m.HubDrive = HubDrive != 0; m.RelaxLen = RelaxLen; m.VMinSlip = VMinSlip; m.VMinLat = VMinLat;
                m.Rho = Rho; m.WindX = WindX; m.WindY = WindY;
                m.CondOn = CondOn != 0; m.PowerScalePct = PowerScalePct; m.PowerV1Kmh = PowerV1Kmh; m.PowerV2Kmh = PowerV2Kmh; m.PowerAtV2Pct = PowerAtV2Pct;
                m.RackDof = RackDof != 0; m.RackMass = RackMass; m.RackK = RackK; m.RackC = RackC; m.RackFric = RackFric; m.RackRp = RackRp; m.RackStopK = RackStopK; m.RackStopC = RackStopC;
                m.RackCmdLimit = RackCmdLimit; m.MaxRack = MaxRack;
                m.KappaTc = KappaTc; m.KappaAbs = KappaAbs; m.TcOn = TcOn != 0; m.AbsOn = AbsOn != 0; m.TcEllipse = TcEllipse != 0; m.EllN = EllN;
                m.AeroNominal.ClA = AeroNomClA; m.AeroNominal.CdA = AeroNomCdA; m.AeroNominal.FrontShare = AeroNomFront; m.AeroLive = AeroLive != 0; m.AeroRefFront = AeroRefFront; m.AeroRefRear = AeroRefRear;
                m.CgX = CgX; m.CgY = CgY; m.CgZ = CgZ; m.AeroRearFraction = AeroRearFraction;
                m.pt.ratio = PtRatio; m.pt.efficiency = PtEfficiency; m.pt.powerLimitKw = PtPowerLimitKw; m.pt.motors = (int)PtMotors; m.pt.singleDiff = PtSingleDiff != 0;
                m.pt.motorDragInSolve = PtMotorDragInSolve != 0; m.pt.rpmLimit = PtRpmLimit; m.pt.kt = PtKt; m.pt.windingR = PtWindingR; m.pt.inverterLoss = PtInverterLoss;
                m.RollingResistance = RollingResistance; m.BiasFront = BiasFront; m.VehAeroRho = VehAeroRho;
                break;
            }
            case 2: {
                if (len != 60) { err = "corner scalars"; return false; }
                for (int i = 0; i < 4; i++) {
                    m.Mw[i] = q.d(); m.Xc[i] = q.d(); m.Yc[i] = q.d(); m.Kt[i] = q.d(); m.Ct[i] = q.d(); m.Delta0[i] = q.d(); m.Rw[i] = q.d(); m.Fz0[i] = q.d();
                    m.Iw[i] = q.d(); m.WcZ0[i] = q.d(); m.CpX0[i] = q.d(); m.CpY0[i] = q.d(); m.TbMax[i] = q.d(); m.Driven[i] = q.b(); m.TanAlphaRef[i] = q.d();
                }
                break;
            }
            case 3: {
                int id = q.k(); Curve c; if (!readCurve(q, c)) { err = "curve"; return false; }
                if (id == 0) m.pt.torque = c; else if (id == 1) m.pt.rotLoss = c; else if (id == 2) m.pt.spinLoss = c;
                else if (id == 3) { m.pt.env = c; m.pt.hasEnv = true; } else if (id == 4) m.rackFor = c; else if (id == 5) m.dp.steerFor = c;
                break;
            }
            case 4: {
                int a = q.k(), k = q.k(); if (a < 0 || a > 1 || k < 0 || k > 2) { err = "spring index"; return false; }
                SpringCurve& sc = m.springCurves[a][k]; sc.linear = q.b(); sc.k0 = q.d(); int mm = q.k(); sc.xs = q.vec(mm); sc.fs = q.vec(mm);
                if (!sc.linear && mm < 2) { err = "spring table"; return false; }
                break;
            }
            case 5: {
                int a = q.k(), w = q.k(); if (a < 0 || a > 1 || w < 0 || w > 2) { err = "damper index"; return false; }
                Damper& d = w == 0 ? m.springs[a].heave : w == 1 ? m.springs[a].roll : m.springs[a].corner;
                d.lsb = q.d(); d.hsb = q.d(); d.kb = q.d(); d.lsr = q.d(); d.hsr = q.d(); d.kr = q.d(); readCurve(q, d.table);
                break;
            }
            case 6: {
                int a = q.k(); if (a < 0 || a > 1) { err = "axle index"; return false; }
                AxleSprings& sp = m.springs[a]; sp.arbWheelRate = q.d(); sp.bumpStopTravel = q.d(); sp.droopLimit = q.d(); sp.bumpStopRate = q.d();
                break;
            }
            case 7: {
                int i = q.k(); if (i < 0 || i > 3) { err = "corner index"; return false; }
                CornerTable& ct = m.corner[i]; ct.left = q.b(); ct.steered = q.b(); ct.nz = q.k(); ct.nr = q.k(); ct.rackStep = q.d();
                ct.Z.set(q.vec(ct.nz)); ct.Rack.set(q.vec(ct.nr)); int nn = ct.nz * ct.nr;
                ct.Nx = q.vec(nn); ct.Ny = q.vec(nn); ct.Nz = q.vec(nn); ct.CpX = q.vec(nn); ct.CpY = q.vec(nn); ct.CpZ = q.vec(nn);
                ct.dCpX = q.vec(nn); ct.dCpY = q.vec(nn); ct.dWcX = q.vec(nn);
                if (!q.ok || ct.nz < 1 || ct.nr < 1) { err = "corner table"; return false; }
                seen[7] = true;
                break;
            }
            case 8: {
                int a = q.k(); if (a < 0 || a > 1) { err = "rocker index"; return false; }
                Rocker& rk = m.rockers[a]; rk.present = q.b(); rk.corner = q.b(); int mm = q.k();
                rk.tableZ.set(q.vec(mm)); rk.theta[0] = q.vec(mm); rk.theta[1] = q.vec(mm);
                for (int s = 0; s < 2; s++) { rk.pivFor[s] = q.v3(); rk.axis[s] = q.v3(); rk.hev[s] = q.v3(); rk.rol[s] = q.v3(); }
                if (rk.present && mm < 2) { err = "rocker table"; return false; }
                break;
            }
            case 9: {
                int i = q.k(); if (i < 0 || i > 3) { err = "tyre index"; return false; }
                if (!m.tyre[i].load(blob + start + 1, len - 1)) { err = "tyre record has " + std::to_string(len - 1) + " values, expected " + std::to_string(Tyre::fieldCount()); return false; }
                q.i = len;
                break;
            }
            case 10: {
                AeroModel& a = m.aero; a.live = q.b(); a.useMap = q.b();
                a.F0 = q.d(); a.R0 = q.d(); a.FMin = q.d(); a.FMax = q.d(); a.RMin = q.d(); a.RMax = q.d(); a.YawMax = q.d();
                a.UseF = q.b(); a.UseR = q.b(); a.UseF2 = q.b(); a.UseR2 = q.b(); a.UseFR = q.b(); a.UseYaw = q.b();
                int k = q.k(); a.CFront = q.vec(k); a.CRear = q.vec(k); a.CDrag = q.vec(k);
                a.base.ClA = q.d(); a.base.CdA = q.d(); a.base.FrontShare = q.d();
                a.sourcesActive = q.b(); a.refSpeedKmh = q.d(); a.clAScale = q.d(); a.cdAScale = q.d(); a.balShift = q.d();
                if (a.useMap && (k < 1 || k > 7)) { err = "aero map"; return false; }
                break;
            }
            case 11: {
                int id = q.k(); ParamSource ps; if (!readSource(q, ps)) { err = "param source"; return false; }
                if (id == 0) m.bias = ps; else if (id == 1) m.aero.clA = ps; else if (id == 2) m.aero.cdA = ps; else if (id == 3) m.aero.bal = ps;
                else if (id == 4) m.dp.relaxSrc = ps; else if (id == 5) m.dp.padMu = ps; else if (id == 6) m.dp.assistSrc = ps;
                else if (id == 7) m.dp.sideSrc = ps; else if (id == 8) m.dp.yawSrc = ps; else if (id == 9) m.dp.rollSrc = ps;
                else if (id == 10) m.springs[0].bumpSrc = ps; else if (id == 11) m.springs[1].bumpSrc = ps;
                break;
            }
            case 12: {
                bool single = q.b(); m.pt.lsdPreload = q.d(); m.pt.lsdLockDrive = q.d(); m.pt.lsdLockCoast = q.d();
                m.pt.lsdOn = single && (m.pt.lsdPreload > 0 || m.pt.lsdLockDrive > 0 || m.pt.lsdLockCoast > 0);
                break;
            }
            case 13: {
                Depth& d = m.dp;
                d.XCop = q.d(); d.AeroSideOn = q.b(); d.TwistOn = q.b(); d.TwK = q.d(); d.TwC = q.d(); d.TwShare = q.d();
                d.BrakeHyd = q.b(); d.PedalMax = q.d(); d.PedalRatio = q.d(); d.BalanceBarFront = q.d(); d.McFrontMm = q.d(); d.McRearMm = q.d(); d.KneeBar = q.d(); d.Slope = q.d(); d.BrakeKF = q.d(); d.BrakeKR = q.d();
                d.BrakeThermal = q.b(); d.CoolPerSpeed = q.d(); d.DiscCp = q.d(); d.AmbientC = q.d(); d.InitialDiscC = q.d(); d.RelaxSourced = q.b(); d.AssistOn = q.b(); d.AssistGain = q.d(); d.SwInertia = q.d();
                d.TvOn = q.b(); d.TvKp = q.d(); d.TvKi = q.d(); d.TvMaxDelta = q.d(); d.TvUs = q.d(); d.TvMu = q.d(); d.TvFrontShare = q.d(); d.Diff = q.k(); d.ViscousCoupling = q.d(); d.SpoolCoupling = q.d(); d.CompOn = q.b(); d.MaxLineBar = q.d();
                for (int i = 0; i < 4; i++) { d.DiscM[i] = q.d(); d.DiscCool[i] = q.d(); }
                for (int a = 0; a < 2; a++) { d.SteerPerFy[a] = q.d(); d.ToePerFx[a] = q.d(); d.SteerPerMz[a] = q.d(); d.CamberPerFy[a] = q.d(); d.ElemFric[a] = q.d(); d.FricV[a] = q.d(); m.springs[a].reboundRate = q.d(); }
                break;
            }
            default: break; // unknown records are skipped (newer writer)
        }
        if (!q.ok) { err = "record " + std::to_string(tag) + " is malformed"; return false; }
        r.i = start + len;
    }
    if (!r.ok) { err = "blob truncated"; return false; }
    if (!seen[7]) { err = "no corner tables"; return false; }
    m.nDriven = 0; for (int i = 0; i < 4; i++) if (m.Driven[i]) m.nDriven++;
    return true;
}

} // namespace ed

using namespace ed;

extern "C" {

ED_API int ed_abi_version(void) { return ED_ABI_VERSION; }
ED_API const char* ed_build_info(void) {
    return "C++17, built " __DATE__;
}

ED_API void* ed_model_create(const double* blob, int n, char* err, int errlen) {
    Model* m = nullptr;
    try {
        m = new Model();
        std::string e;
        if (!parseModel(*m, blob, n, e)) {
            if (err && errlen > 0) { std::snprintf(err, (size_t)errlen, "%s", e.c_str()); }
            delete m; return nullptr;
        }
        return m;
    } catch (...) {
        delete m;
        if (err && errlen > 0) std::snprintf(err, (size_t)errlen, "%s", "out of memory");
        return nullptr;
    }
}
ED_API void ed_model_free(void* model) { delete static_cast<Model*>(model); }
ED_API void ed_model_set_wind(void* model, double wx, double wy) { auto* m = static_cast<Model*>(model); m->WindX = wx; m->WindY = wy; }

ED_API void ed_derivative(const void* model, const double* x, const ed_controls* c, double* dx, double* out, const double* road4) {
    const Model& m = *static_cast<const Model*>(model);
    if (road4) m.Derivative(x, *c, dx, out, road4[0], road4[1], road4[2], road4[3]);
    else m.Derivative(x, *c, dx, out, 0, 0, 0, 0);
}

ED_API void ed_derivative_env(const void* model, const double* x, const ed_controls* c, double* dx, double* out, const double* road4, const double* env) {
    const Model& m = *static_cast<const Model*>(model); Env e; const Env* pe = unpackEnv(env, e) ? &e : nullptr;
    if (road4) m.Derivative(x, *c, dx, out, road4[0], road4[1], road4[2], road4[3], pe);
    else m.Derivative(x, *c, dx, out, 0, 0, 0, 0, pe);
}
ED_API void ed_step_env(const void* model, const void* road, const double* env, int method, double* hist, double dt, double* x, const ed_controls* c, double* distance) {
    Env e; const Env* pe = unpackEnv(env, e) ? &e : nullptr;
    stepM(*static_cast<const Model*>(model), static_cast<const Road*>(road), pe, method, hist, dt, x, *c, *distance);
}
ED_API void ed_steps_env(const void* model, const void* road, const double* env, int method, double* hist, double dt, int n, double* x, const ed_controls* c, double* distance) {
    Env e; const Env* pe = unpackEnv(env, e) ? &e : nullptr; const Model& m = *static_cast<const Model*>(model); const Road* r = static_cast<const Road*>(road);
    for (int i = 0; i < n; i++) stepM(m, r, pe, method, hist, dt, x, *c, *distance);
}
ED_API void ed_outputs_env(const void* model, const void* road, const double* env, double distance, const double* x, const ed_controls* c, double* out) {
    Env e; const Env* pe = unpackEnv(env, e) ? &e : nullptr;
    outputs(*static_cast<const Model*>(model), static_cast<const Road*>(road), distance, x, *c, out, pe);
}

ED_API void* ed_road_create(const double* zl, const double* zr, int n, double dx, double len) {
    try { Road* r = new Road(); r->zl.assign(zl, zl + n); r->zr.assign(zr, zr + n); r->dx = dx; r->len = len; return r; } catch (...) { return nullptr; }
}
ED_API void ed_road_free(void* road) { delete static_cast<Road*>(road); }

ED_API void ed_step(const void* model, const void* road, double dt, double* x, const ed_controls* c, double* distance) {
    rk4Step(*static_cast<const Model*>(model), static_cast<const Road*>(road), dt, x, *c, *distance);
}
ED_API void ed_steps(const void* model, const void* road, double dt, int n, double* x, const ed_controls* c, double* distance) {
    const Model& m = *static_cast<const Model*>(model); const Road* r = static_cast<const Road*>(road);
    for (int i = 0; i < n; i++) rk4Step(m, r, dt, x, *c, *distance);
}
ED_API void ed_outputs(const void* model, const void* road, double distance, const double* x, const ed_controls* c, double* out) {
    outputs(*static_cast<const Model*>(model), static_cast<const Road*>(road), distance, x, *c, out);
}

ED_API void* ed_track_create(const double* S_, const double* X_, const double* Y_, const double* Psi_, const double* K_, int n, double length, int closed) {
    if (n < 2) return nullptr;
    try {
        Track* t = new Track();
        t->S.assign(S_, S_ + n); t->X.assign(X_, X_ + n); t->Y.assign(Y_, Y_ + n); t->Psi.assign(Psi_, Psi_ + n); t->K.assign(K_, K_ + n);
        t->N = n; t->Length = length; t->Closed = closed != 0; return t;
    } catch (...) { return nullptr; }
}
ED_API void ed_track_free(void* track) { delete static_cast<Track*>(track); }
ED_API void ed_track_project(const void* track, double x, double y, double sGuess, double window, double* s, double* n) {
    static_cast<const Track*>(track)->Project(x, y, sGuess, window, *s, *n);
}

ED_API void* ed_driver_create(const void* model, const void* track, const double* vRef, const double* aRef, int n, const double* st) {
    if (!model || !track || n < 1) return nullptr;
    try {
        Driver* d = new Driver();
        d->m = static_cast<const Model*>(model); d->path = static_cast<const Track*>(track);
        d->vRef.assign(vRef, vRef + n); d->aRef.assign(aRef, aRef + n); d->localScale.assign((size_t)n, 1.0);
        d->previewTime = st[0]; d->lateralGain = st[1]; d->headingGain = st[2]; d->speedGain = st[3]; d->yawRateGain = st[4];
        d->wheelbase = d->m->XFront - d->m->XRear;
        return d;
    } catch (...) { return nullptr; }
}
ED_API void ed_driver_free(void* driver) { delete static_cast<Driver*>(driver); }
ED_API void ed_driver_set_scale(void* driver, const double* localScale, int n, double speedScale) {
    Driver* d = static_cast<Driver*>(driver);
    if (localScale && n == (int)d->localScale.size()) std::memcpy(d->localScale.data(), localScale, sizeof(double) * (size_t)n);
    d->speedScale = speedScale;
}
ED_API void ed_driver_update(const void* driver, double* state, const double* x, double dt, ed_controls* c) {
    const Driver* d = static_cast<const Driver*>(driver);
    DriverState st; std::memcpy(&st, state, sizeof(st));
    *c = d->Update(st, x, dt);
    std::memcpy(state, &st, sizeof(st));
}
ED_API double ed_driver_vref(const void* driver, double s) { return static_cast<const Driver*>(driver)->VRefAt(s); }

ED_API double ed_nmpc_cost(const void* driver, const double* pp, const double* bandLo, const double* bandHi, int nBand,
                           const double* x0, const double* drvState, const double* zz, int nz) {
    NmpcParams p;
    p.horizon = pp[0]; p.predDt = pp[1]; p.blockLen = pp[2]; p.nb = (int)pp[3]; p.tol = pp[4];
    p.WTrack = pp[5]; p.WBand = pp[6]; p.WSlip = pp[7]; p.WSmooth = pp[8]; p.WOver = pp[9]; p.WUnder = pp[10]; p.WTerm = pp[11];
    p.OverMargin = pp[12]; p.UnderMargin = pp[13]; p.SlipLimit = pp[14]; p.SteerCorr = pp[15];
    DriverState st; std::memcpy(&st, drvState, sizeof(st));
    return nmpcCost(*static_cast<const Driver*>(driver), p, bandLo, bandHi, nBand, x0, st, zz, nz);
}

} // extern "C"
