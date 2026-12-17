// EastDynamics multibody engine - the car in Project Chrono (see edc_car.hpp).
#include "edc_car.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono_vehicle/ChWorldFrame.h"
#include "chrono_vehicle/wheeled_vehicle/ChAxle.h"
#include "chrono_thirdparty/rapidjson/document.h"

namespace edc {

static const double MM = 0.001;

// ================================================================== geometry
static bool readVec(const rapidjson::Value& v, ChVector3d& out) {
    if (!v.IsArray() || v.Size() != 3) return false;
    out = ChVector3d(v[0].GetDouble(), v[1].GetDouble(), v[2].GetDouble()) * MM;
    return true;
}
static double num(const rapidjson::Value& o, const char* k, double d) {
    if (!o.IsObject() || !o.HasMember(k) || !o[k].IsNumber()) return d;
    return o[k].GetDouble();
}
static std::string str(const rapidjson::Value& o, const char* k, const std::string& d) {
    if (!o.IsObject() || !o.HasMember(k) || !o[k].IsString()) return d;
    return o[k].GetString();
}
static bool boolean(const rapidjson::Value& o, const char* k, bool d) {
    if (!o.IsObject() || !o.HasMember(k) || !o[k].IsBool()) return d;
    return o[k].GetBool();
}

bool parseGeometry(const std::string& json, Geometry& g, std::string& err) {
    rapidjson::Document d; d.Parse(json.c_str());
    if (d.HasParseError() || !d.IsObject()) { err = "geometry JSON does not parse"; return false; }
    if (!d.HasMember("axles") || !d["axles"].IsArray() || d["axles"].Size() != 2) { err = "geometry needs two axles (front, rear)"; return false; }
    for (int a = 0; a < 2; a++) {
        const auto& A = d["axles"][a]; AxleGeom& ax = g.ax[a];
        ax.name = str(A, "name", a == 0 ? "front" : "rear");
        ax.steered = boolean(A, "steered", a == 0);
        std::string on = str(A, "rodOn", "upper"); ax.rodOn = on == "lower" ? 1 : on == "upright" ? 2 : 0;
        ax.pullrod = str(A, "rod", "push") == "pull";
        ax.cornerSprings = str(A, "springs", "heaveroll") == "corner";
        for (int s = 0; s < 2; s++) {
            const char* sk = s == 0 ? "left" : "right";
            if (!A.HasMember(sk)) { err = ax.name + ": missing side " + sk; return false; }
            const auto& S = A[sk]; CornerGeom& c = ax.c[s];
            const auto& P = S["points"];
            struct { const char* k; ChVector3d* v; bool* has; bool req; } pts[] = {
                {"contact", &c.contact, nullptr, true}, {"wheelc", &c.wheelc, nullptr, true}, {"brg_o", &c.brg_o, nullptr, true}, {"brg_i", &c.brg_i, nullptr, true},
                {"uwb_f", &c.uwb_f, nullptr, true}, {"uwb_r", &c.uwb_r, nullptr, true}, {"uwb_o", &c.uwb_o, nullptr, true},
                {"lwb_f", &c.lwb_f, nullptr, true}, {"lwb_r", &c.lwb_r, nullptr, true}, {"lwb_o", &c.lwb_o, nullptr, true},
                {"toe_i", &c.toe_i, nullptr, true}, {"toe_o", &c.toe_o, nullptr, true},
                {"rod_w", &c.rod_w, &c.hasRod, false}, {"rod_r", &c.rod_r, nullptr, false}, {"rk_f", &c.rk_f, &c.hasRocker, false}, {"rk_r", &c.rk_r, nullptr, false},
                {"heave", &c.heave, &c.hasHeave, false}, {"roll", &c.roll, &c.hasRoll, false}, {"spr_r", &c.spr_r, &c.hasSprR, false}, {"spr_c", &c.spr_c, &c.hasSprC, false}};
            for (auto& p : pts) {
                bool ok = P.HasMember(p.k) && readVec(P[p.k], *p.v);
                if (p.has) *p.has = ok;
                if (!ok && p.req) { err = ax.name + " " + sk + ": missing hardpoint " + p.k; return false; }
            }
            if (c.hasRod && !(P.HasMember("rod_r") && readVec(P["rod_r"], c.rod_r))) c.hasRod = false;
            if (c.hasRocker && !(P.HasMember("rk_r") && readVec(P["rk_r"], c.rk_r))) c.hasRocker = false;
            if (!c.hasRod) c.hasRocker = false;
            if (S.HasMember("parts") && S["parts"].IsObject()) {
                for (auto it = S["parts"].MemberBegin(); it != S["parts"].MemberEnd(); ++it) {
                    const auto& v = it->value; if (!v.IsObject()) continue;
                    ChVector3d at; if (!v.HasMember("at") || !readVec(v["at"], at)) continue;
                    c.parts[it->name.GetString()] = {num(v, "mass", 0), at};
                    if (v.HasMember("inertia") && v["inertia"].IsArray() && v["inertia"].Size() == 3 && v["inertia"][0].IsNumber() && v["inertia"][1].IsNumber() && v["inertia"][2].IsNumber())
                        c.partInertia[it->name.GetString()] = ChVector3d(std::max(0.0, v["inertia"][0].GetDouble()), std::max(0.0, v["inertia"][1].GetDouble()), std::max(0.0, v["inertia"][2].GetDouble()));
                }
            }
        }
    }
    const auto& C = d["chassis"];
    g.chassisMass = num(C, "mass", 0);
    if (!C.HasMember("com") || !readVec(C["com"], g.chassisCom)) { err = "chassis com"; return false; }
    if (C.HasMember("inertia") && C["inertia"].IsArray() && C["inertia"].Size() == 3)
        g.chassisInertia = ChVector3d(C["inertia"][0].GetDouble(), C["inertia"][1].GetDouble(), C["inertia"][2].GetDouble());
    if (g.chassisMass <= 0) { err = "chassis mass must be positive"; return false; }
    g.rackMass = num(d, "rackMass", 0.5); g.pinionMass = num(d, "pinionMass", 0);
    g.tyreWidth = num(d, "tyreWidth", 190) * MM;
    g.wheelInertia = num(d, "wheelInertia", 0);
    if (d.HasMember("compliance")) {
        const auto& K = d["compliance"];
        g.comp.pickupRadial = num(K, "pickupRadial", 0); g.comp.pickupAxial = num(K, "pickupAxial", 0); g.comp.ballJoint = num(K, "ballJoint", 0);
        g.comp.toeLink = num(K, "toeLink", 0); g.comp.rod = num(K, "rod", 0); g.comp.rockerPivot = num(K, "rockerPivot", 0); g.comp.rackMount = num(K, "rackMount", 0);
        g.comp.dampingRatio = num(K, "damping", 0.002);
    }
    if (d.HasMember("sim")) {
        const auto& S = d["sim"];
        g.dt = num(S, "dt", 5e-4); g.kappaRelax = num(S, "kappaRelax", 0);
        std::string col = str(S, "collision", "envelope"); g.collision = col == "single" ? 0 : col == "four" ? 1 : 2;
        g.solver = str(S, "solver", "");
    }
    // sparse LU for the rigid car (fastest); QR when there is compliance (stiff bushings and links make LU pivoting fragile)
    if (g.solver.empty()) g.solver = g.comp.any() ? "sparse_qr" : "sparse_lu";
    return true;
}

// ================================================================== terrain
double Kerb::height(double x, double y) const {
    double c = std::cos(psi), s = std::sin(psi), dx = x - x0, dy = y - y0;
    double a = dx * c + dy * s, n = -dx * s + dy * c;
    if (a < 0 || a > length || n < n0 || n > n1) return 0;
    switch (profile) {
        case 1: {  // ribbed / sawtooth kerb: ramps up over the pitch, drops back
            double f = std::fmod(a, pitch) / pitch; return h * (f < 0.5 ? 2 * f : 2 * (1 - f));
        }
        case 2: return h * 0.5 * (1 - std::cos(2 * CH_PI * a / pitch));  // sine bumps
        case 3: return h;                                                 // step
        default: {                                                        // trapezoid with ramps on both ends
            double r = std::max(1e-3, std::min(ramp, 0.5 * length));
            if (a < r) return h * a / r;
            if (a > length - r) return h * (length - a) / r;
            return h;
        }
    }
}

void EdTerrain::makeIsoRoad(int roadClass, double gd, double length, int seed, double halfTrack, bool circle) {
    rmode = circle ? 2 : 1; rhalf = halfTrack; rdx = 0.02; rlen = std::max(10.0, length + 10);
    int n = (int)(rlen / rdx) + 2; zl.assign(n, 0); zr.assign(n, 0);
    static const double ClassGd[] = {0, 16e-6, 64e-6, 256e-6, 1024e-6};
    double gd0 = gd > 0 ? gd : ClassGd[std::min(4, std::max(0, roadClass))];
    if (gd0 <= 0) return;
    std::mt19937 rng(seed); std::uniform_real_distribution<double> U(0, 2 * CH_PI);
    const int K = 160; const double nmin = 0.02, nmax = 8.0, n0 = 0.1;
    for (int k = 0; k < K; k++) {
        double nk = nmin * std::pow(nmax / nmin, (k + 0.5) / K), dn = nk * (std::pow(nmax / nmin, 1.0 / K) - 1);
        double A = std::sqrt(2 * gd0 * std::pow(nk / n0, -2) * dn);
        double phL = U(rng), phR = nk < 0.15 ? phL : U(rng);  // long waves correlated left / right
        for (int i = 0; i < n; i++) { double x = i * rdx; zl[i] += A * std::cos(2 * CH_PI * nk * x + phL); zr[i] += A * std::cos(2 * CH_PI * nk * x + phR); }
    }
}

double EdTerrain::roughAt(double x, double y) const {
    if (rmode == 0 || zl.empty()) return 0;
    double s, n;
    if (rmode == 1) { s = x; n = y; }
    else { double dx = x - cx, dy = y - cy, r = std::sqrt(dx * dx + dy * dy); s = cR * std::atan2(dy, dx); if (s < 0) s += 2 * CH_PI * cR; n = cR - r; }
    s = std::fmod(s, rlen); if (s < 0) s += rlen;
    double f = s / rdx; int i = (int)f; double t = f - i; int j = std::min(i + 1, (int)zl.size() - 1); i = std::min(i, (int)zl.size() - 1);
    double hl = zl[i] + (zl[j] - zl[i]) * t, hr = zr[i] + (zr[j] - zr[i]) * t;
    double w = rhalf > 0 ? (n + rhalf) / (2 * rhalf) : 0.5; w = std::max(0.0, std::min(1.0, w));
    return hr + (hl - hr) * w;  // left track at +rhalf, right at -rhalf
}

double EdTerrain::GetHeight(const ChVector3d& loc) const {
    double x = loc.x(), y = loc.y(), z = 0;
    if (pads) {
        for (int i = 0; i < 4; i++) {
            double dx = x - padAt[i].x(), dy = y - padAt[i].y();
            if (dx * dx + dy * dy < padR * padR) return padZ[i];
        }
        return -1;  // no ground between the pads
    }
    z += roughAt(x, y);
    for (const auto& k : kerbs) z += k.height(x, y);
    if (gnx > 1 && gny > 1) {
        double fx = (x - gx0) / gdx, fy = (y - gy0) / gdy;
        fx = std::max(0.0, std::min(fx, gnx - 1.000001)); fy = std::max(0.0, std::min(fy, gny - 1.000001));
        int i = (int)fx, j = (int)fy; double tx = fx - i, ty = fy - j;
        auto G = [&](int a, int b) { return grid[(size_t)b * gnx + a]; };
        z += (1 - tx) * (1 - ty) * G(i, j) + tx * (1 - ty) * G(i + 1, j) + (1 - tx) * ty * G(i, j + 1) + tx * ty * G(i + 1, j + 1);
    }
    return z;
}

ChVector3d EdTerrain::GetNormal(const ChVector3d& loc) const {
    const double h = 0.005;
    double zx1 = GetHeight(loc + ChVector3d(h, 0, 0)), zx0 = GetHeight(loc - ChVector3d(h, 0, 0));
    double zy1 = GetHeight(loc + ChVector3d(0, h, 0)), zy0 = GetHeight(loc - ChVector3d(0, h, 0));
    ChVector3d n(-(zx1 - zx0) / (2 * h), -(zy1 - zy0) / (2 * h), 1);
    return n.GetNormalized();
}

double EdTerrain::GripAt(double x, double y) const {
    double g = baseGrip;
    for (const auto& p : grip) if (x >= p.x0 && x <= p.x1 && y >= p.y0 && y <= p.y1) g *= p.factor;
    return g;
}
float EdTerrain::GetCoefficientFriction(const ChVector3d& loc) const { return (float)GripAt(loc.x(), loc.y()); }

// ================================================================== tyre
EdTyre::EdTyre(const std::string& name, const ed::Model& m, int i, const Geometry& g)
    : ChForceElementTire(name), corner(i), left(i % 2 == 0), M(m) {
    Kt = m.Kt[i]; Ct = m.Ct[i]; width = g.tyreWidth;
    R0 = m.WcZ0[i] * MM + m.Delta0[i];  // unloaded radius: design wheel centre height plus the static deflection
    sigmaK = g.kappaRelax;
    m_collision_type = g.collision == 0 ? CollisionType::SINGLE_POINT : g.collision == 1 ? CollisionType::FOUR_POINTS : CollisionType::ENVELOPE;
}

void EdTyre::Initialize(std::shared_ptr<ChWheel> wheel) {
    ChForceElementTire::Initialize(wheel);
    ConstructAreaDepthTable(R0, area2depth);
}

void EdTyre::Synchronize(double time, const ChTerrain& terrain) {
    WheelState ws = m_wheel->GetState();
    ChMatrix33<> A(ws.rot);
    ChVector3d dn = A.GetAxisY();  // spindle axis, +y (left) on both sides
    float mu = 1;
    contact = DiscTerrainCollision(m_collision_type, terrain, ws.pos, dn, R0, width, area2depth, m_data.frame, m_data.depth, mu);
    m_data.in_contact = contact;
    omega = ws.omega;
    // camber: the outboard spin axis against the road normal (negative = top in)
    ChVector3d nOut = left ? dn : -dn;
    ChVector3d gn = contact ? m_data.frame.rot.GetAxisZ() : ChVector3d(0, 0, 1);
    camber = -std::asin(std::max(-1.0, std::min(1.0, Vdot(nOut, gn))));
    if (!contact) {
        Fz = Fx = Fy = Mz = 0; m_data.normal_force = 0; m_tireforce.force = VNULL; m_tireforce.moment = VNULL;
        kappa = 0; Re = R0; return;
    }
    m_data.vel = m_data.frame.TransformDirectionParentToLocal(ws.lin_vel);
    vx = m_data.vel.x(); vy = m_data.vel.y();
    // normal load: the 15-DOF tyre spring (Kt on the deflection, Ct on its rate)
    double fz = Kt * m_data.depth - Ct * m_data.vel.z();
    if (fz <= 0) { fz = 0; contact = false; m_data.in_contact = false; Fz = Fx = Fy = Mz = 0; m_tireforce.force = VNULL; m_tireforce.moment = VNULL; return; }
    Fz = fz; m_data.normal_force = fz;
    Re = R0 - M.Delta0[corner] - (fz - M.Fz0[corner]) / Kt;  // = Rw - (Fz - Fz0) / Kt, as the 15-DOF model
    alphaSS = ed::Atan2(-vy, ed::mx(std::fabs(vx), M.VMinLat));
    if (M.RelaxLen <= 0) alpha = alphaSS;
    kappaSS = ed::clamp((omega * Re - vx) / ed::mx(std::fabs(vx), M.VMinSlip), -1, 1);
    kappa = sigmaK > 0 ? kappaState : kappaSS;
    grip = static_cast<const EdTerrain&>(terrain).GripAt(m_data.frame.pos.x(), m_data.frame.pos.y());
    double fx, fy, mz;
    M.tyre[corner].VehicleForces(left, kappa, alpha, camber, fz, fx, fy, mz);
    Fx = fx * grip; Fy = fy * grip; Mz = mz * grip;
    if (static_cast<const EdTerrain&>(terrain).padsFloat) Fx = Fy = Mz = 0;
    cpos = m_data.frame.pos;
    m_tireforce.force = ChVector3d(Fx, Fy, Fz);
    m_tireforce.moment = ChVector3d(0, 0, Mz);
}

void EdTyre::Advance(double step) {
    if (!contact) return;
    if (M.RelaxLen > 0) {
        double k = (std::fabs(vx) + 0.5) / M.RelaxLen * step;  // first-order lag, as the 15-DOF model's slip-angle state
        alpha += (alphaSS - alpha) * std::min(1.0, k);
    }
    if (sigmaK > 0) {
        double k = (std::fabs(vx) + 0.5) / sigmaK * step;
        kappaState += (kappaSS - kappaState) * std::min(1.0, k);
    }
}

// ================================================================== steering
class ColumnForce : public ChLinkTSDA::ForceFunctor {
  public:
    ColumnForce(EdSteering* s, double L0) : st(s), l0(L0) {}
    double evaluate(double time, double rest_length, double length, double vel, const ChLinkTSDA& link) override {
        const ed::Model& M = st->M;
        double x = (length - l0) * 1000, v = vel * 1000;  // mm, mm/s (+ = rack toward +y)
        double cmd = ed::clamp(st->cmd, -M.RackCommandLimit(), M.RackCommandLimit());
        double f = (M.RackK * (cmd - x) + M.RackC * (st->cmdRate - v)) * 1e-3;
        st->lastForce = f;
        double over = std::fabs(x) - M.MaxRack;
        double fs = over > 0 ? -ed::sgn(x) * M.RackStopK * over * 1e-3 - M.RackStopC * v * 1e-3 : 0;
        return f + fs - M.RackFric * v * 1e-3;  // + pushes the rack toward +y (lengthens the link)
    }
  private:
    EdSteering* st; double l0;
};

EdSteering::EdSteering(const std::string& name, const ed::Model& m, const AxleGeom& ax, double lm, double pm, double mk)
    : ChSteering(name), M(m), linkMass(lm), pinionMass(pm), mountK(mk) {
    linkPos = 0.5 * (ax.c[0].toe_i + ax.c[1].toe_i);
}

void EdSteering::Construct(std::shared_ptr<ChChassis> chassis, const ChVector3d&, const ChQuaternion<>&) {
    chassisBody = chassis->GetBody();
    auto sys = chassisBody->GetSystem();
    ChFrame<> X = chassisBody->GetFrameRefToAbs();
    ChVector3d p = X.TransformPointLocalToParent(linkPos);
    ChVector3d yAxis = X.TransformDirectionLocalToParent(ChVector3d(0, 1, 0));
    m_link = chrono_types::make_shared<ChBody>();
    m_link->SetName(m_name + "_rack"); m_link->SetPos(p); m_link->SetRot(X.GetRot());
    m_link->SetMass(std::max(0.05, linkMass)); m_link->SetInertiaXX(ChVector3d(0.01, 1e-4, 0.01));
    sys->AddBody(m_link);
    // prismatic along the chassis y axis (z of the joint frame)
    prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->SetName(m_name + "_prismatic");
    prismatic->Initialize(chassisBody, m_link, ChFrame<>(p, X.GetRot() * QuatFromAngleX(-CH_PI_2)));
    sys->AddLink(prismatic);
    // the pinion (and column) inertia reflected to the rack rides on the rack body; its weight and its share of the
    // chassis' acceleration are cancelled every step (Synchronize), so it only resists rack travel relative to the chassis
    m_link->SetMass(std::max(0.05, linkMass) + std::max(0.0, pinionMass));
    accIdx = m_link->AddAccumulator();
    const double off = 2.0;
    ChVector3d p2 = p - off * yAxis;
    if (M.RackDof) {
        column = chrono_types::make_shared<ChLinkTSDA>();
        column->SetName(m_name + "_column");
        column->Initialize(chassisBody, m_link, false, p2, p);
        column->SetRestLength(off);
        column->RegisterForceFunctor(chrono_types::make_shared<ColumnForce>(this, off));
        sys->AddLink(column);
    } else {
        actuator = chrono_types::make_shared<ChLinkLockLinActuator>();
        actuator->SetName(m_name + "_actuator");
        actuator->Initialize(chassisBody, m_link, false, ChFrame<>(p, X.GetRot()), ChFrame<>(p2, X.GetRot()));
        actuator->SetDistanceOffset(off);
        actuator->SetActuatorFunction(chrono_types::make_shared<ChFunctionConst>(0));
        sys->AddLink(actuator);
    }
}

void EdSteering::Synchronize(double, const DriverInputs&) {
    m_link->EmptyAccumulator(accIdx);
    if (pinionMass > 1e-6) {
        ChVector3d aCh = chassisBody->PointAccelerationLocalToParent(chassisBody->TransformPointParentToLocal(m_link->GetPos()));
        m_link->AccumulateForce(accIdx, pinionMass * (aCh - ChVector3d(0, 0, -ed::G)), m_link->GetPos(), false);
    }
    if (actuator) {
        double x = ed::clamp(cmd, -M.MaxRack, M.MaxRack) * 1e-3;
        if (auto f = std::dynamic_pointer_cast<ChFunctionConst>(actuator->GetActuatorFunction())) f->SetConstant(x);
    }
}

double EdSteering::RackMm() const {
    ChVector3d d = chassisBody->GetFrameRefToAbs().TransformPointParentToLocal(m_link->GetPos()) - linkPos;
    return d.y() * 1000;
}
double EdSteering::RackForce() const {
    // the tyres' force on the rack (+ pushes the rack toward +), the 15-DOF model's convention: the column holds it
    if (column) return -lastForce;
    if (actuator) { auto w = actuator->GetReaction2(); return -w.force.z(); }
    return 0;
}
void EdSteering::InitializeInertiaProperties() { m_mass = linkMass + pinionMass; m_com = ChFrame<>(linkPos, QUNIT); m_inertia.setZero(); }
void EdSteering::UpdateInertiaProperties() { m_xform = m_parent->GetTransform().TransformLocalToParent(m_rel_xform); }

// ================================================================== suspension elements
class ElementForce : public ChLinkTSDA::ForceFunctor {
  public:
    ElementForce(const ed::Model& m, int a, int e, bool corner) : M(m), a(a), e(e), corner(corner) {}
    double evaluate(double, double, double length, double vel, const ChLinkTSDA&) override {
        const ed::SpringCurve& curve = M.springCurves[a][corner ? 2 : e];
        const ed::Damper& damper = corner ? M.springs[a].corner : (e == 0 ? M.springs[a].heave : M.springs[a].roll);
        double fs = curve.force(M.L0[a][e] - length * 1000) + M.Preload[a][e];
        double fd = -damper.force(vel);
        last = fs + fd; lastDamper = fd;
        return last;  // + = compression (pushes the mounts apart)
    }
    double last = 0, lastDamper = 0;
  private:
    const ed::Model& M; int a, e; bool corner;
};

static ChVector3d centroid(std::initializer_list<ChVector3d> pts) { ChVector3d c(0, 0, 0); for (auto& p : pts) c += p; return c / (double)pts.size(); }

// inertia (about the centroid of the masses) of point masses, plus a floor so no body is singular
static ChVector3d pointInertia(const std::vector<std::pair<double, ChVector3d>>& pm, ChVector3d& com, double& mass, double floorR = 0.02) {
    mass = 0; com = ChVector3d(0, 0, 0);
    for (auto& p : pm) { mass += p.first; com += p.second * p.first; }
    if (mass <= 0) { mass = 1e-3; com = pm.empty() ? ChVector3d(0, 0, 0) : pm[0].second; }
    else com /= mass;
    ChVector3d I(0, 0, 0);
    for (auto& p : pm) {
        ChVector3d r = p.second - com;
        I += ChVector3d(r.y() * r.y() + r.z() * r.z(), r.x() * r.x() + r.z() * r.z(), r.x() * r.x() + r.y() * r.y()) * p.first;
    }
    double f = mass * floorR * floorR;
    return ChVector3d(std::max(I.x(), f), std::max(I.y(), f), std::max(I.z(), f));
}

static ChQuaternion<> axisFrame(const ChVector3d& from, const ChVector3d& to) {
    // frame whose z axis points from 'from' to 'to'
    ChVector3d z = (to - from).GetNormalized();
    ChVector3d x = std::fabs(z.x()) < 0.9 ? ChVector3d(1, 0, 0) : ChVector3d(0, 1, 0);
    ChVector3d y = Vcross(z, x).GetNormalized(); x = Vcross(y, z);
    ChMatrix33<> R; R.SetFromDirectionAxes(x, y, z);
    return R.GetQuaternion();
}

// bushing for a joint: K_lin on the constrained translations; K_rot on the constrained rotations (a revolute pivot held by two
// pickups at spacing L resists rotation off its axis with about 2 k (L/2)^2); the free DOFs stay free
static std::shared_ptr<ChJoint::BushingData> bushing(double radialNmm, double damp, double krot = 0) {
    if (radialNmm <= 0) return nullptr;
    auto b = chrono_types::make_shared<ChJoint::BushingData>();
    double k = radialNmm * 1000;
    b->K_lin = k; b->D_lin = k * damp;
    b->K_rot = krot; b->D_rot = krot * damp;
    b->K_lin_dof = 0; b->D_lin_dof = 0; b->K_rot_dof = 0; b->D_rot_dof = 0;
    return b;
}

// a compliant two-force link (wishbone leg, toe link, rod) along its axis: F = -k (L - L0) - c dL/dt (+ pushes apart)
class AxialLinkForce : public ChLinkTSDA::ForceFunctor {
  public:
    AxialLinkForce(double k, double c, double L0) : k(k), c(c), L0(L0) {}
    double evaluate(double, double, double length, double vel, const ChLinkTSDA&) override { return -k * (length - L0) - c * vel; }
  private:
    double k, c, L0;
};

EdSuspension::EdSuspension(const std::string& name, const ed::Model& m, int a, const AxleGeom& ax, const Compliance& comp, double wheelInertia)
    : ChGenericWheeledSuspension(name), G(ax), axle(a) {
    const char* sfx[2] = {"_L", "_R"};
    const CornerGeom& L = ax.c[0];
    // spindle: wheel centre and the bearing line (outboard -> inboard is the spin axis) of the left side, mirrored
    ChVector3d out = (L.brg_o - L.brg_i).GetNormalized();
    camber = -std::asin(out.z());
    toe = std::atan2(out.x(), out.y());
    spMass = std::max(0.5, L.mass("hub") + L.mass("rotor"));
    // the wheel spins on the spindle (its gyroscopic moments are real); the motor's inertia reflected to the wheel
    // (rotor x ratio^2) is on the 1-D axle shaft: it adds to the spin inertia without a gyroscopic moment of that size
    double IwTot = m.Iw[2 * a], Iw = wheelInertia > 0 ? std::min(wheelInertia, IwTot) : IwTot;
    spInertia = ChVector3d(0.5 * Iw, Iw, 0.5 * Iw);
    axleInertia = std::max(1e-4, IwTot - Iw);

    // masses: the upright carries the upright, calliper and motor; links are massless (half their mass to each end);
    // wishbones are bodies only when the rod is mounted on them (else two-force legs, half to each end)
    std::vector<std::pair<double, ChVector3d>> up[2], uwbBody[2], lwbBody[2], rk[2];
    for (int s = 0; s < 2; s++) {
        const CornerGeom& c = ax.c[s];
        ChVector3d upc = 0.5 * (c.brg_o + c.brg_i);
        up[s].push_back({c.mass("upright"), c.at("upright", upc)});
        up[s].push_back({c.mass("cal"), c.at("cal", upc)});
        up[s].push_back({c.mass("motor"), c.at("motor", upc)});
        up[s].push_back({0.5 * c.mass("toe"), c.toe_o});
        armBody[0][s] = c.hasRod && ax.rodOn == 0;
        armBody[1][s] = c.hasRod && ax.rodOn == 1;
        ChVector3d ucg = centroid({c.uwb_f, c.uwb_r, c.uwb_o}), lcg = centroid({c.lwb_f, c.lwb_r, c.lwb_o});
        if (armBody[0][s]) { for (auto& p : {c.uwb_f, c.uwb_r, c.uwb_o}) uwbBody[s].push_back({c.mass("uwb") / 3, p}); uwbBody[s].push_back({0.5 * c.mass("rod"), c.rod_w}); }
        else up[s].push_back({0.5 * c.mass("uwb"), c.uwb_o});
        if (armBody[1][s]) { for (auto& p : {c.lwb_f, c.lwb_r, c.lwb_o}) lwbBody[s].push_back({c.mass("lwb") / 3, p}); lwbBody[s].push_back({0.5 * c.mass("rod"), c.rod_w}); }
        else up[s].push_back({0.5 * c.mass("lwb"), c.lwb_o});
        if (c.hasRod && ax.rodOn == 2) up[s].push_back({0.5 * c.mass("rod"), c.rod_w});
        if (c.hasRocker) {
            std::vector<ChVector3d> rp = {c.rk_f, c.rk_r, c.rod_r};
            if (c.hasHeave) rp.push_back(c.heave);
            if (c.hasRoll) rp.push_back(c.roll);
            if (c.hasSprR) rp.push_back(c.spr_r);
            for (auto& p : rp) rk[s].push_back({c.mass("rocker") / rp.size(), p});
            rk[s].push_back({0.5 * c.mass("rod"), c.rod_r});
        }
        (void)ucg; (void)lcg;
    }
    // the upright is a mirrored body (the spindle attaches to it): left side's mass properties
    {
        ChVector3d com; double mass; ChVector3d I = pointInertia(up[0], com, mass, 0.04);
        I += L.inertia("upright") + L.inertia("cal") + L.inertia("motor");  // the parts' own inertia, where given
        DefineBody("upright", true, com, QUNIT, std::max(0.2, mass), I, ChVector3d(0, 0, 0));
    }
    auto bdBall = bushing(comp.ballJoint, comp.dampingRatio);
    // a distance constraint, or a stiff spring along the link when it has compliance (N/mm)
    auto link = [&](const std::string& nm, BodyIdentifier b1, BodyIdentifier b2, const ChVector3d& p1, const ChVector3d& p2, double kNmm) {
        if (kNmm > 0) {
            double k = kNmm * 1000, L0 = (p2 - p1).Length();
            DefineTSDA(nm, false, b1, b2, p1, p2, L0, chrono_types::make_shared<AxialLinkForce>(k, k * comp.dampingRatio, L0));
        } else DefineDistanceConstraint(nm, false, b1, b2, p1, p2);
    };
    for (int s = 0; s < 2; s++) {
        const CornerGeom& c = ax.c[s]; std::string S = sfx[s];
        BodyIdentifier upright("upright", s == 0 ? LEFT : RIGHT);
        // wishbones
        for (int w = 0; w < 2; w++) {
            const ChVector3d& pf = w == 0 ? c.uwb_f : c.lwb_f; const ChVector3d& pr = w == 0 ? c.uwb_r : c.lwb_r; const ChVector3d& po = w == 0 ? c.uwb_o : c.lwb_o;
            std::string nm = (w == 0 ? "uwb" : "lwb") + S;
            if (armBody[w][s]) {
                ChVector3d com; double mass; ChVector3d I = pointInertia(w == 0 ? uwbBody[s] : lwbBody[s], com, mass);
                I += c.inertia(w == 0 ? "uwb" : "lwb");
                DefineBody(nm, false, com, QUNIT, std::max(0.05, mass), I, ChVector3d(0, 0, 0));
                ChVector3d mid = 0.5 * (pf + pr); double h = 0.5 * (pr - pf).Length();
                auto bdPick = bushing(comp.pickupRadial, comp.dampingRatio, 2 * comp.pickupRadial * 1000 * h * h);
                DefineJoint(nm + "_pivot", false, ChJoint::Type::REVOLUTE, ChassisIdentifier(), BodyIdentifier(nm), mid, axisFrame(pf, pr), bdPick);
                // an arm held only by bushings and a compliant rod does not solve reliably: its ball joint then stays ideal
                bool rodCompliant = comp.rod > 0 || comp.rockerPivot > 0;
                bool keepBall = bdPick && rodCompliant && bdBall;
                if (keepBall) notes.push_back(nm + ": ball joint kept rigid (pickup, ball-joint and rod compliance together on the rod-carrying arm)");
                DefineJoint(nm + "_bj", false, ChJoint::Type::SPHERICAL, BodyIdentifier(nm), upright, po, QUNIT, keepBall ? nullptr : bdBall);
            } else {
                // two-force legs: front and rear leg from the chassis pickups to the ball joint on the upright
                // (the pickup compliance acts along the leg: in series with a rigid tube it is the leg's axial stiffness)
                // ball-joint compliance in series with each leg
                double kp = comp.pickupRadial, kb = comp.ballJoint, kLeg = kp > 0 && kb > 0 ? 1 / (1 / kp + 1 / kb) : kp > 0 ? kp : kb;
                link(nm + "_front", ChassisIdentifier(), upright, pf, po, kLeg);
                link(nm + "_rear", ChassisIdentifier(), upright, pr, po, kLeg);
                legs[s].push_back(nm + "_front"); legs[s].push_back(nm + "_rear");
            }
        }
        // toe link (tie rod on the rack, or toe link on the chassis)
        if (ax.steered) link("toe" + S, SteeringIdentifier(), upright, c.toe_i, c.toe_o, comp.toeLink);
        else link("toe" + S, ChassisIdentifier(), upright, c.toe_i, c.toe_o, comp.toeLink);
        // rocker and rod
        if (c.hasRocker) {
            ChVector3d com; double mass; ChVector3d I = pointInertia(rk[s], com, mass);
            I += c.inertia("rocker");
            DefineBody("rocker" + S, false, com, QUNIT, std::max(0.05, mass), I, ChVector3d(0, 0, 0));
            // the rocker pivot stays an ideal revolute; its compliance is carried as series compliance of the rod (it acts in
            // the rod's load path and mainly softens the motion ratio). A bushed rocker pivot does not solve reliably here.
            DefineJoint("rocker" + S + "_pivot", false, ChJoint::Type::REVOLUTE, ChassisIdentifier(), BodyIdentifier("rocker" + S),
                        0.5 * (c.rk_f + c.rk_r), axisFrame(c.rk_f, c.rk_r));
            BodyIdentifier wheelEnd = ax.rodOn == 0 ? BodyIdentifier("uwb" + S) : ax.rodOn == 1 ? BodyIdentifier("lwb" + S) : upright;
            double kr = comp.rod, kp = comp.rockerPivot, kRod = kr > 0 && kp > 0 ? 1 / (1 / kr + 1 / kp) : kr > 0 ? kr : kp;
            link("rod" + S, wheelEnd, BodyIdentifier("rocker" + S), c.rod_w, c.rod_r, kRod);
        }
    }
    // spring / damper elements (force laws of the 15-DOF model)
    const CornerGeom& Lc = ax.c[0]; const CornerGeom& Rc = ax.c[1];
    if (Lc.hasRocker && Rc.hasRocker) {
        if (ax.cornerSprings) {
            for (int s = 0; s < 2; s++) {
                const CornerGeom& c = ax.c[s]; if (!c.hasSprR || !c.hasSprC) continue;
                DefineTSDA(std::string("spring") + sfx[s], false, BodyIdentifier(std::string("rocker") + sfx[s]), ChassisIdentifier(), c.spr_r, c.spr_c,
                           (c.spr_r - c.spr_c).Length(), chrono_types::make_shared<ElementForce>(m, a, s, true));
            }
        } else {
            if (Lc.hasHeave && Rc.hasHeave)
                DefineTSDA("heave", false, BodyIdentifier("rocker_L"), BodyIdentifier("rocker_R"), Lc.heave, Rc.heave, (Lc.heave - Rc.heave).Length(),
                           chrono_types::make_shared<ElementForce>(m, a, 0, false));
            if (Lc.hasRoll && Rc.hasRoll)
                DefineTSDA("roll", false, BodyIdentifier("rocker_L"), BodyIdentifier("rocker_R"), Lc.roll, Rc.roll, (Lc.roll - Rc.roll).Length(),
                           chrono_types::make_shared<ElementForce>(m, a, 1, false));
        }
    }
}

// ================================================================== vehicle
void EdVehicle::Initialize(const ChCoordsys<>& pos, double fwdVel) {
    m_chassis->Initialize(this, pos, fwdVel, VehicleCollisionFamily::CHASSIS_FAMILY);
    if (!m_steerings.empty()) m_steerings[0]->Initialize(m_chassis, ChVector3d(0, 0, 0), QUNIT);
    for (size_t a = 0; a < m_axles.size(); a++)
        m_axles[a]->Initialize(m_chassis, nullptr, (int)a == steeredAxle && !m_steerings.empty() ? m_steerings[0] : nullptr, ChVector3d(0, 0, 0), ChVector3d(0, 0, 0), 0, 0, 0);
    ChWheeledVehicle::Initialize(pos, fwdVel);
}

// ================================================================== recorder
void Recorder::add(const std::string& k, double v, const char* unit) {
    auto it = idx.find(k);
    if (it == idx.end()) { idx[k] = (int)names.size(); names.push_back(k); units.push_back(unit); cols.emplace_back(); cols.back().reserve(4096); it = idx.find(k); }
    cols[it->second].push_back(v);
}
bool Recorder::writeCsv(const std::string& path, std::string& err) const {
    std::ofstream f(std::filesystem::u8path(path)); if (!f) { err = "cannot write " + path; return false; }  // UTF-8 path, also on Windows
    for (size_t j = 0; j < names.size(); j++) f << (j ? "," : "") << names[j] << " [" << units[j] << "]";
    f << "\n";
    size_t n = rows(); for (auto& c : cols) n = std::min(n, c.size());
    char buf[64];
    for (size_t i = 0; i < n; i++) {
        for (size_t j = 0; j < cols.size(); j++) {
            double v = cols[j][i];
            if (std::isfinite(v)) std::snprintf(buf, sizeof buf, "%.9g", v); else std::snprintf(buf, sizeof buf, "nan");
            if (j) f << ","; f << buf;
        }
        f << "\n";
    }
    return true;
}

// ================================================================== the car
EdCar::EdCar(const ed::Model& model, const Geometry& g) : M(model), G(g) {
    frontAxleX = M.CgX * MM + M.XFront; rearAxleX = M.CgX * MM + M.XRear; copZ = M.CgZ * MM + M.ZCop;
}
EdCar::~EdCar() { veh.reset(); steering.reset(); susp[0].reset(); susp[1].reset(); for (auto& t : tyre) t.reset(); sys.reset(); }

void EdCar::Build(double x, double y, double psi, double speed, bool fixedChassis) {
    veh.reset(); steering.reset(); susp[0].reset(); susp[1].reset(); for (auto& t : tyre) t.reset(); links.clear(); acc.clear();
    sys.reset(new ChSystemNSC());
    sys->SetGravitationalAcceleration(ChVector3d(0, 0, -ed::G));
    if (G.solver == "sparse_lu") { auto s = chrono_types::make_shared<ChSolverSparseLU>(); s->LockSparsityPattern(true); sys->SetSolver(s); }
    else { auto s = chrono_types::make_shared<ChSolverSparseQR>(); s->LockSparsityPattern(true); sys->SetSolver(s); }
    sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys->SetMaxPenetrationRecoverySpeed(1.0);
    if (!terrain) terrain = chrono_types::make_shared<EdTerrain>();

    // chassis: the sprung parts the multibody model does not model as bodies (chassis, lumps, half of every link that
    // ends on the chassis), with the chassis inertia about the new centre of mass
    std::vector<std::pair<double, ChVector3d>> pm; pm.push_back({G.chassisMass, G.chassisCom});
    for (int a = 0; a < 2; a++)
        for (int s = 0; s < 2; s++) {
            const CornerGeom& c = G.ax[a].c[s];
            bool uBody = c.hasRod && G.ax[a].rodOn == 0, lBody = c.hasRod && G.ax[a].rodOn == 1;
            if (!uBody) pm.push_back({0.5 * c.mass("uwb"), centroid({c.uwb_f, c.uwb_r})});
            if (!lBody) pm.push_back({0.5 * c.mass("lwb"), centroid({c.lwb_f, c.lwb_r})});
            if (!G.ax[a].steered) pm.push_back({0.5 * c.mass("toe"), c.toe_i});
            if (!c.hasRocker && c.hasRod) pm.push_back({0.5 * c.mass("rod"), c.rod_r});
            if (!c.hasRocker) pm.push_back({c.mass("rocker"), c.at("rocker", c.rod_r)});
        }
    ChVector3d com; double mass; ChVector3d Ipm = pointInertia(pm, com, mass, 0);
    ChVector3d I = G.chassisInertia + Ipm;  // own inertia about its COM plus every mass about the combined COM
    comZ0 = com.z();
    // the K&C rig holds the chassis with a lock joint to a ground body (a fixed chassis body does not mix with bushing loads)
    auto chassis = chrono_types::make_shared<EdChassis>("chassis", mass, com, I, false);

    veh = std::make_shared<EdVehicle>(sys.get(), "EastDynamics");
    veh->wb = frontAxleX - rearAxleX;
    std::vector<std::shared_ptr<ChAxle>> axles;
    int steered = G.ax[0].steered ? 0 : G.ax[1].steered ? 1 : -1;
    double rackLinkMass = G.rackMass;
    if (steered >= 0) {
        rackLinkMass += 0.5 * (G.ax[steered].c[0].mass("toe") + G.ax[steered].c[1].mass("toe"));
        steering = std::make_shared<EdSteering>("steering", M, G.ax[steered], rackLinkMass, G.pinionMass, G.comp.rackMount);
    }
    veh->steeredAxle = steered;
    for (int a = 0; a < 2; a++) {
        susp[a] = std::make_shared<EdSuspension>(G.ax[a].name, M, a, G.ax[a], G.comp, G.wheelInertia);
        auto ax = chrono_types::make_shared<ChAxle>();
        ax->m_suspension = susp[a];
        auto wl = chrono_types::make_shared<EdWheel>(G.ax[a].name + "_wheel_L", M.WcZ0[2 * a] * MM, G.tyreWidth);
        auto wr = chrono_types::make_shared<EdWheel>(G.ax[a].name + "_wheel_R", M.WcZ0[2 * a + 1] * MM, G.tyreWidth);
        ax->m_wheels = {wl, wr};
        axles.push_back(ax);
    }
    veh->SetParts(chassis, axles, steering);
    ChQuaternion<> q = QuatFromAngleZ(psi);
    veh->Initialize(ChCoordsys<>(ChVector3d(x, y, 0), q), speed);
    // every body moves with the chassis from the start: Chrono gives the forward speed to the chassis only, and the
    // uprights, arms, rockers, rack and spindles starting at rest took about 15 % of the speed away in the first step
    // (an impulse that also showed as a link-load spike of hundreds of kN at t = 0)
    {
        ChVector3d v0 = veh->GetChassisBody()->GetPosDt();
        for (auto& b : sys->GetBodies()) if (b != veh->GetChassisBody() && !b->IsFixed()) b->SetPosDt(v0);
    }
    for (int a = 0; a < 2; a++)
        for (int s = 0; s < 2; s++) {
            int i = 2 * a + s;
            tyre[i] = std::make_shared<EdTyre>(G.ax[a].name + (s == 0 ? "_tyre_L" : "_tyre_R"), M, i, G);
            veh->InitializeTire(tyre[i], axles[a]->m_wheels[s], VisualizationType::NONE,
                                G.collision == 0 ? ChTire::CollisionType::SINGLE_POINT : G.collision == 1 ? ChTire::CollisionType::FOUR_POINTS : ChTire::CollisionType::ENVELOPE);
            wc0[i] = G.ax[a].c[s].wheelc;
            // wheels spinning at the road speed
            auto sp = susp[a]->GetSpindle(s == 0 ? LEFT : RIGHT);
            double om = speed / std::max(0.1, M.Rw[i]);
            sp->SetAngVelLocal(ChVector3d(0, om, 0));
        }
    // the spindle angular velocity is not enough: the axle shafts carry the spin too
    // (Chrono's axle-to-spindle coupling is along -y: the shaft speed is minus the spindle's spin about its y axis)
    for (int a = 0; a < 2; a++) for (int s = 0; s < 2; s++) susp[a]->GetAxle(s == 0 ? LEFT : RIGHT)->SetPosDt(-speed / std::max(0.1, M.Rw[2 * a + s]));
    // accumulators: chassis, spindles, uprights
    acc.push_back(veh->GetChassisBody()->AddAccumulator());
    for (int i = 0; i < 4; i++) acc.push_back(susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT)->AddAccumulator());
    for (int i = 0; i < 4; i++) {
        std::string nm = G.ax[i / 2].name + "_upright" + (i % 2 == 0 ? "_L" : "_R");
        uprights[i] = nullptr;
        for (auto& b : sys->GetBodies()) if (b->GetName() == nm) uprights[i] = b;
        if (!uprights[i]) throw std::runtime_error("upright body " + nm + " not found");
        acc.push_back(uprights[i]->AddAccumulator());
    }
    if (fixedChassis) {
        auto ground = chrono_types::make_shared<ChBody>(); ground->SetName("ground"); ground->SetFixed(true); sys->AddBody(ground);
        auto hold = chrono_types::make_shared<ChLinkLockLock>(); hold->SetName("rig_chassis_hold");
        hold->Initialize(veh->GetChassisBody(), ground, ChFrame<>(veh->GetChassisBody()->GetPos(), QUNIT));
        sys->AddLink(hold);
    }
    // wheel locks for the rig (disabled until used): a pure constraint on the spin of the spindle relative to the upright
    // (the spindle revolute holds the rest). A speed motor here carries an internal state variable, and switching such a
    // link on after the system was set up let the wheels spin on the "locked" pads, with large spurious link loads.
    for (int i = 0; i < 4; i++) {
        auto lk = chrono_types::make_shared<ChLinkMateGeneric>(false, false, false, false, false, true);
        lk->SetName(G.ax[i / 2].name + "_wheel_lock" + (i % 2 == 0 ? "_L" : "_R"));
        LockFrame(i, lk);
        lk->SetDisabled(true);
        sys->AddLink(lk); locks[i] = lk;
    }
    brakesLocked = false;
    IndexLinks();
    // every spring-damper goes into the implicit step with its Jacobian (finite differences of the force law): compliant
    // links are stiff, and with a compliant rod the rocker is a light, fast DOF whose damper would go unstable explicitly
    for (auto& l : sys->GetLinks())
        if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(l)) t->IsStiff(true);
    energy = 0;
}

void EdCar::LockFrame(int i, const std::shared_ptr<ChLinkMateGeneric>& lk) {
    // the lock's z axis on the spin axis (spindle y), at the wheel's present angle
    auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
    lk->Initialize(sp, uprights[i], ChFrame<>(sp->GetPos(), sp->GetRot() * QuatFromAngleX(-CH_PI_2)));
}

void EdCar::LockWheels(bool on) {
    bool change = on != brakesLocked;
    brakesLocked = on;
    for (int i = 0; i < 4; i++) if (auto& l = locks[i]) {
        if (on && change) {
            LockFrame(i, l);
            // stop the spin relative to the upright (and the axle shaft with it) as the lock engages
            auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
            ChVector3d ay = sp->GetRotMat().GetAxisY(), w = sp->GetAngVelParent(), wu = uprights[i]->GetAngVelParent();
            sp->SetAngVelParent(w - ay * Vdot(w - wu, ay));
            susp[i / 2]->GetAxle(i % 2 == 0 ? LEFT : RIGHT)->SetPosDt(-Vdot(wu, ay));   // the axle shaft turns as -(spin about spindle y)
        }
        l->SetDisabled(!on);
    }
    // the constraint set changed: the direct solver's locked sparsity pattern must be rebuilt
    if (change) if (auto ds = std::dynamic_pointer_cast<ChDirectSolverLS>(sys->GetSolver())) ds->ForceSparsityPatternUpdate();
}

void EdCar::IndexLinks() {
    links.clear();
    for (auto& l : sys->GetLinks()) links[l->GetName()] = l;
}
std::shared_ptr<ChLinkBase> EdCar::Link(const std::string& name) const { auto it = links.find(name); return it == links.end() ? nullptr : it->second; }

double EdCar::Time() const { return sys->GetChTime(); }

void EdCar::ChassisState(double& X, double& Y, double& psi, double& u, double& v, double& r) const {
    auto b = veh->GetChassisBody();
    ChVector3d p = b->GetPos();
    ChMatrix33<> R = b->GetRotMat();
    ChVector3d xa = R.GetAxisX();
    X = p.x(); Y = p.y(); psi = std::atan2(xa.y(), xa.x());
    ChVector3d vl = b->GetRot().RotateBack(b->GetPosDt());
    u = vl.x(); v = vl.y();
    r = b->GetAngVelLocal().z();
}
ChVector3d EdCar::LocalAccel() const { auto b = veh->GetChassisBody(); return b->GetRot().RotateBack(b->GetPosDt2()); }
// Chrono's ZYX Cardan angles come back as (x: attitude = pitch, y: bank = roll, z: heading)
double EdCar::Roll() const { auto q = veh->GetChassisBody()->GetFrameRefToAbs().GetRot(); return q.GetCardanAnglesZYX().y(); }
double EdCar::Pitch() const { auto q = veh->GetChassisBody()->GetFrameRefToAbs().GetRot(); return q.GetCardanAnglesZYX().x(); }
double EdCar::Heave() const { return veh->GetChassisBody()->GetPos().z() - comZ0; }

double EdCar::Travel(int i) const {
    auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
    ChVector3d p = veh->GetChassisBody()->GetFrameRefToAbs().TransformPointParentToLocal(sp->GetPos());
    return p.z() - wc0[i].z();
}
double EdCar::TravelRate(int i) const {
    auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT); auto ch = veh->GetChassisBody();
    ChVector3d vrel = sp->GetPosDt() - ch->GetFrameRefToAbs().PointSpeedLocalToParent(ch->GetFrameRefToAbs().TransformPointParentToLocal(sp->GetPos()));
    return ch->GetRot().RotateBack(vrel).z();
}
double EdCar::WheelSteer(int i) const {
    auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
    ChVector3d ax = veh->GetChassisBody()->GetRot().RotateBack(sp->GetRotMat().GetAxisY());  // +y spindle axis in the chassis frame
    // heading of the wheel = the spin axis turned by -90 deg: (ax.y, -ax.x)
    return std::atan2(-ax.x(), ax.y());
}
double EdCar::WheelCamberBody(int i) const {
    auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
    ChVector3d ax = veh->GetChassisBody()->GetRot().RotateBack(sp->GetRotMat().GetAxisY());
    ChVector3d out = i % 2 == 0 ? ax : -ax;
    return -std::asin(std::max(-1.0, std::min(1.0, out.z())));
}

std::shared_ptr<ChLinkTSDA> EdCar::Element(int a, int e) const {
    std::string base = G.ax[a].name + "_";
    std::string nm = G.ax[a].cornerSprings ? base + (e == 0 ? "spring_L" : "spring_R") : base + (e == 0 ? "heave" : "roll");
    return std::dynamic_pointer_cast<ChLinkTSDA>(Link(nm));
}
double EdCar::ElementLength(int a, int e) const { auto t = Element(a, e); return t ? t->GetLength() : std::nan(""); }
double EdCar::ElementVelocity(int a, int e) const { auto t = Element(a, e); return t ? t->GetVelocity() : std::nan(""); }
double EdCar::ElementForce(int a, int e) const { auto t = Element(a, e); return t ? t->GetForce() : std::nan(""); }
double EdCar::DamperForce(int a, int e) const {
    auto t = Element(a, e); if (!t) return std::nan("");
    const ed::Damper& damper = G.ax[a].cornerSprings ? M.springs[a].corner : (e == 0 ? M.springs[a].heave : M.springs[a].roll);
    return -damper.force(t->GetVelocity());
}

double EdCar::RideHeightChange(bool front) const {
    auto X = veh->GetChassisBody()->GetFrameRefToAbs();
    ChVector3d p0(front ? frontAxleX : rearAxleX, 0, comZ0);
    ChVector3d p = X.TransformPointLocalToParent(p0);
    return p.z() - terrain->GetHeight(p) - comZ0;
}

void EdCar::DriverState(double* x) const {
    for (int k = 0; k < ED_STATE_N; k++) x[k] = 0;
    double X, Y, psi, u, v, r; ChassisState(X, Y, psi, u, v, r);
    x[ed::S::X] = X; x[ed::S::Y] = Y; x[ed::S::Psi] = psi; x[ed::S::U] = u; x[ed::S::V] = v; x[ed::S::R] = r;
    for (int i = 0; i < 4; i++) x[ed::S::Om + i] = tyre[i]->omega;
    if (steering) { x[ed::S::Rack] = steering->RackMm(); }
}

// ------------------------------------------------------------------ powertrain, brakes, TC / ABS (as the 15-DOF model)
void EdCar::ApplyTorques() {
    double X, Y, psi, u, v, r; ChassisState(X, Y, psi, u, v, r);
    double throttle = ed::clamp(ctl.Throttle, 0, 1), brake = ed::clamp(ctl.Brake, 0, 1);
    double biasNow = M.BiasSourced ? M.BiasAt(u) : 0;
    double Td[4], pmech = 0, om[4], xs[ED_STATE_N] = {};
    for (int i = 0; i < 4; i++) { om[i] = tyre[i]->omega; xs[ed::S::Om + i] = om[i]; }
    for (int i = 0; i < 4; i++) { Td[i] = throttle * M.MaxWheelTorque(i, om[i]); pmech += Td[i] * ed::mx(0, om[i]); }
    double plim = M.pt.powerLimitKw * 1000 * M.pt.efficiency * (M.CondOn ? M.PowerFactor(u * 3.6) : 1);
    if (pmech > plim && pmech > 0) { double f = plim / pmech; for (int i = 0; i < 4; i++) Td[i] *= f; }
    M.ApplyLsd(Td, xs);
    double pm = 0;
    for (int i = 0; i < 4; i++) {
        const EdTyre& t = *tyre[i];
        double td = Td[i], ell = 1;
        if (M.TcEllipse) { double ra = std::fabs(ed::Tan(t.alpha)) / M.TanAlphaRef[i]; ell = ed::mx(0.3, ra >= 1 ? 0 : M.EllN == 2 ? std::sqrt(1 - ra * ra) : ed::Pow(1 - ed::Pow(ra, M.EllN), 1 / M.EllN)); }
        double kTc = M.KappaTc * ell, kAbs = M.KappaAbs * ell;
        if (M.TcOn && td > 0 && t.kappa > kTc) td *= ed::mx(0, 1 - (t.kappa - kTc) / 0.04);
        double tb = brake * (M.BiasSourced ? (i < 2 ? biasNow : 1 - biasNow) * M.TbTotal / 2 : M.TbMax[i]);
        if (M.AbsOn && tb > 0 && t.kappa < -kAbs) tb *= ed::mx(0, 1 - (-t.kappa - kAbs) / 0.04);
        double o = om[i];
        double tbs = o > 0.5 ? tb : o < -0.5 ? -tb : tb * o / 0.5;
        double rr = M.RollingResistance * t.Fz * t.Re * ed::sgn(o);
        double mdrag = M.MotorDragHub(i, o);
        td += extraDrive[i];
        driveT[i] = td; brakeT[i] = tbs; pm += td * ed::mx(0, o);
        // torque on the spindle about its axis; reactions: brakes and hub motors on the upright, inboard motors on the chassis
        auto sp = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
        ChVector3d axw = sp->GetRotMat().GetAxisY();
        double onWheel = td - tbs - rr - mdrag + extraTorque[i];
        sp->AccumulateTorque(acc[1 + i], axw * onWheel, false);
        double outboard = (M.HubDrive ? td - mdrag : 0) - tbs, inboard = M.HubDrive ? 0 : td - mdrag;
        if (auto up = Upright(i)) up->AccumulateTorque(acc[5 + i], -axw * outboard, false);
        veh->GetChassisBody()->AccumulateTorque(acc[0], -axw * inboard, false);
    }
    powerMech = pm;
}

// ------------------------------------------------------------------ stops, anti-roll bar, wheel-rate springs, aero, rig loads
void EdCar::ApplyCornerForces() {
    auto ch = veh->GetChassisBody();
    auto X = ch->GetFrameRefToAbs();
    ChVector3d zc = X.TransformDirectionLocalToParent(ChVector3d(0, 0, 1));
    double s[4], sd[4];
    for (int i = 0; i < 4; i++) { s[i] = Travel(i); sd[i] = TravelRate(i); stopForce[i] = arbForce[i] = 0; }
    for (int a = 0; a < 2; a++) {
        const ed::AxleSprings& sp = M.springs[a];
        int iL = 2 * a, iR = iL + 1;
        double Q[2] = {0, 0};
        if (!M.rockers[a].present) {
            // no rockers: the corner spring and damper act at the wheel (wheel rates)
            for (int k = 0; k < 2; k++) { int i = iL + k; Q[k] += -M.Fz0Sprung(i) - M.springCurves[a][2].force(s[i] * 1000) + sp.corner.force(-sd[i]); }
        }
        if (sp.arbWheelRate > 0) { double fa = 0.5 * sp.arbWheelRate * (s[iL] - s[iR]) * 1000; Q[0] -= fa; Q[1] += fa; arbForce[iL] = -fa; arbForce[iR] = fa; }
        for (int k = 0; k < 2; k++) {
            int i = iL + k; double st = ed::Model::Stops(sp, s[i] * 1000); stopForce[i] = st; Q[k] += st;
            auto spn = susp[a]->GetSpindle(k == 0 ? LEFT : RIGHT);
            if (Q[k] != 0) {
                spn->AccumulateForce(acc[1 + i], zc * Q[k], spn->GetPos(), false);
                ch->AccumulateForce(acc[0], -zc * Q[k], spn->GetPos(), false);
            }
        }
    }
    // aero (the 15-DOF model's aero at the live ride heights)
    double Xp, Yp, psi, u, v, r; ChassisState(Xp, Yp, psi, u, v, r);
    double ua = u, va = v;
    double wx = M.WindX + windX, wy = M.WindY + windY;
    if (wx != 0 || wy != 0) { double c = std::cos(psi), sn = std::sin(psi); ua = u - (wx * c + wy * sn); va = v - (-wx * sn + wy * c); }
    double q2 = 0.5 * M.Rho * ua * ua;
    aeroFrontRH = M.AeroRefFront + 1000 * RideHeightChange(true); aeroRearRH = M.AeroRefRear + 1000 * RideHeightChange(false);
    aeroC = M.AeroLive ? M.aero.at(aeroFrontRH, aeroRearRH, ed::Atan2(va, ed::mx(std::fabs(ua), 1)) * ed::RAD, ua) : M.AeroNominal;
    aeroDrag = q2 * aeroC.CdA * ed::sgn(ua); aeroDown = q2 * aeroC.ClA;
    double fs = aeroC.FrontShare;
    // points in the vehicle reference frame -> world (a body's "local" frame in Chrono is its centre-of-mass frame)
    auto W = [&](const ChVector3d& p) { return X.TransformPointLocalToParent(p); };
    auto Dw = [&](const ChVector3d& d) { return X.TransformDirectionLocalToParent(d); };
    ch->AccumulateForce(acc[0], Dw(ChVector3d(0, 0, -aeroDown * fs)), W(ChVector3d(frontAxleX, 0, copZ)), false);
    ch->AccumulateForce(acc[0], Dw(ChVector3d(0, 0, -aeroDown * (1 - fs))), W(ChVector3d(rearAxleX, 0, copZ)), false);
    ch->AccumulateForce(acc[0], Dw(ChVector3d(-aeroDrag, 0, 0)), W(ChVector3d(0.5 * (frontAxleX + rearAxleX), 0, copZ)), false);
    // rig loads at the contact patches (world), reacted by the ground (not by the car)
    for (int i = 0; i < 4; i++) {
        if (rigForce[i].Length2() == 0 && rigMz[i] == 0) continue;
        auto spn = susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
        ChVector3d at = tyre[i]->contact ? tyre[i]->cpos : spn->GetPos() - ChVector3d(0, 0, M.Rw[i]);
        spn->AccumulateForce(acc[1 + i], rigForce[i], at, false);
        if (rigMz[i] != 0) spn->AccumulateTorque(acc[1 + i], ChVector3d(0, 0, rigMz[i]), false);
    }
}

void EdCar::Step(double dt) {
    double t = sys->GetChTime();
    veh->GetChassisBody()->EmptyAccumulator(acc[0]);
    for (int i = 0; i < 4; i++) { susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT)->EmptyAccumulator(acc[1 + i]); if (auto up = Upright(i)) up->EmptyAccumulator(acc[5 + i]); }
    if (steering) { steering->cmd = ctl.Rack; steering->cmdRate = ctl.RackRate; }
    DriverInputs in; in.m_steering = 0; in.m_throttle = 0; in.m_braking = 0; in.m_clutch = 0;
    terrain->Synchronize(t);
    veh->Synchronize(t, in, *terrain);
    ApplyTorques();
    ApplyCornerForces();
    terrain->Advance(dt);
    veh->Advance(dt);
    sys->DoStepDynamics(dt);
    // energy (mechanical at the wheels; the electrical chain is the 15-DOF model's job)
    energy += powerMech * dt;
}

// ------------------------------------------------------------------ member loads
static bool linkEnds(const std::shared_ptr<ChLinkBase>& l, ChVector3d& p1, ChVector3d& p2) {
    if (auto d = std::dynamic_pointer_cast<ChLinkDistance>(l)) { p1 = d->GetEndPoint1Abs(); p2 = d->GetEndPoint2Abs(); return true; }
    if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(l)) { p1 = t->GetPoint1Abs(); p2 = t->GetPoint2Abs(); return true; }
    return false;
}
static double axial(const std::shared_ptr<ChLinkBase>& l) {
    // + = tension
    if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(l)) return -t->GetForce();
    auto d = std::dynamic_pointer_cast<ChLinkDistance>(l);
    if (!d) return std::nan("");
    // the reaction on body 2 along the link: + = the link pulls body 2 toward body 1 (tension)
    ChVector3d p1 = d->GetEndPoint1Abs(), p2 = d->GetEndPoint2Abs();
    ChVector3d dir = (p1 - p2).GetNormalized();
    ChWrenchd w = d->GetReaction2();
    ChVector3d fAbs = d->GetFrame2Abs().TransformDirectionLocalToParent(w.force);
    return Vdot(fAbs, dir);
}
static double jointForce(const std::shared_ptr<ChLinkBase>& l) {
    if (!l) return std::nan("");
    ChWrenchd w = l->GetReaction2();
    return w.force.Length();
}

LinkLoads EdCar::Loads(int i) const {
    LinkLoads L; int a = i / 2, s = i % 2; const AxleGeom& ax = G.ax[a]; std::string b = ax.name + "_", S = s == 0 ? "_L" : "_R";
    const CornerGeom& c = ax.c[s];
    for (int w = 0; w < 2; w++) {
        std::string nm = b + (w == 0 ? "uwb" : "lwb") + S;
        double fF, fR, bj;
        if (susp[a]->armBody[w][s]) {
            // A-arm body on a revolute pivot: the pivot reaction (force and moment) split between the two pickups
            // (moment about the axis gives the difference perpendicular to it; the axial component is shared), then
            // each pickup force projected on its leg
            auto piv = Link(nm + "_pivot"), ball = Link(nm + "_bj");
            const ChVector3d& pf = w == 0 ? c.uwb_f : c.lwb_f; const ChVector3d& pr = w == 0 ? c.uwb_r : c.lwb_r; const ChVector3d& po = w == 0 ? c.uwb_o : c.lwb_o;
            fF = fR = std::nan(""); bj = jointForce(ball);
            if (auto lk = std::dynamic_pointer_cast<ChLink>(piv)) {
                ChWrenchd wr = lk->GetReaction2();
                ChFrame<> F2 = lk->GetFrame2Abs();
                ChVector3d F = F2.TransformDirectionLocalToParent(wr.force), Mo = F2.TransformDirectionLocalToParent(wr.torque);
                auto X = veh->GetChassisBody()->GetFrameRefToAbs();
                ChVector3d PF = X.TransformPointLocalToParent(pf), PR = X.TransformPointLocalToParent(pr), PO = X.TransformPointLocalToParent(po);
                ChVector3d e = (PR - PF); double len = e.Length(); e /= len; double h = 0.5 * len;
                ChVector3d D = Vcross(Mo, e) / h;  // (F_front - F_rear) perpendicular to the axis... from e x D = M / h
                D = -D;
                ChVector3d Fa = Vdot(F, e) * e, Fp = F - Fa;
                ChVector3d Ff = 0.5 * (Fp + D) + 0.5 * Fa, Fr = 0.5 * (Fp - D) + 0.5 * Fa;
                // reaction on the arm (body 2): the leg pushes / pulls the arm; tension = force on the arm toward the chassis pickup
                fF = Vdot(Ff, (PF - PO).GetNormalized()); fR = Vdot(Fr, (PR - PO).GetNormalized());
            }
        } else {
            fF = axial(Link(nm + "_front")); fR = axial(Link(nm + "_rear"));
            // ball joint: the two legs meet at the upright
            ChVector3d f1, f2, r1, r2; bj = std::nan("");
            if (linkEnds(Link(nm + "_front"), f1, f2) && linkEnds(Link(nm + "_rear"), r1, r2)) {
                ChVector3d a1 = (f1 - f2).GetNormalized(), a2 = (r1 - r2).GetNormalized();
                bj = (a1 * fF + a2 * fR).Length();
            }
        }
        if (w == 0) { L.uf = fF; L.ur = fR; L.ubj = bj; } else { L.lf = fF; L.lr = fR; L.lbj = bj; }
    }
    L.toe = axial(Link(b + "toe" + S));
    L.rod = axial(Link(b + "rod" + S));
    L.rocker = jointForce(Link(b + "rocker" + S + "_pivot"));
    return L;
}

// ------------------------------------------------------------------ channels (names as the 15-DOF recorder)
void EdCar::Record(Recorder& rec, double sDist, double nOff) {
    static const char* C[4] = {"FL", "FR", "RL", "RR"};
    double X, Y, psi, u, v, r; ChassisState(X, Y, psi, u, v, r);
    ChVector3d acl = LocalAccel();
    rec.add("time", Time(), "s"); rec.add("x", X, "m"); rec.add("y", Y, "m"); rec.add("heading", psi * ed::RAD, "deg");
    rec.add("speed", u, "m/s"); rec.add("speed_kmh", u * 3.6, "km/h"); rec.add("lateral_velocity", v, "m/s");
    rec.add("yaw_rate", r * ed::RAD, "deg/s"); rec.add("ax", acl.x() / ed::G, "g"); rec.add("ay", acl.y() / ed::G, "g");
    rec.add("body_slip", ed::Atan2(v, ed::mx(std::fabs(u), 0.1)) * ed::RAD, "deg");
    rec.add("roll", Roll() * ed::RAD, "deg"); rec.add("pitch", Pitch() * ed::RAD, "deg"); rec.add("heave", Heave() * 1000, "mm");
    ChVector3d w = veh->GetChassisBody()->GetAngVelLocal();
    rec.add("roll_rate", w.x() * ed::RAD, "deg/s"); rec.add("pitch_rate", w.y() * ed::RAD, "deg/s");
    double rack = steering ? steering->RackMm() : 0;
    double cmd = steering ? ed::clamp(ctl.Rack, -M.RackCommandLimit(), M.RackCommandLimit()) : 0;
    rec.add("rack", rack, "mm"); rec.add("rack_command", cmd, "mm"); rec.add("rack_compliance", rack - ed::clamp(ctl.Rack, -M.MaxRack, M.MaxRack), "mm");
    rec.add("rack_force", steering ? steering->RackForce() : 0, "N"); rec.add("steering_torque", steering ? steering->SteeringTorque() : 0, "Nm");
    double steerAvg = 0.5 * (WheelSteer(0) + WheelSteer(1));
    rec.add("steer", steerAvg * ed::RAD, "deg"); rec.add("throttle", ctl.Throttle, "-"); rec.add("brake", ctl.Brake, "-");
    rec.add("throttle_pos", 100 * ed::clamp(ctl.Throttle, 0, 1), "%"); rec.add("brake_pos", 100 * ed::clamp(ctl.Brake, 0, 1), "%");
    { double wb = frontAxleX - rearAxleX, uu = ed::mx(std::fabs(u), 1); rec.add("understeer_angle", (std::fabs(steerAvg) - std::fabs(wb * r / uu)) * ed::RAD, "deg"); }
    if (!std::isnan(sDist)) { rec.add("distance", sDist, "m"); rec.add("lateral_offset", nOff, "m"); }
    double fzSum[2] = {0, 0}, ltf = 0, ltr = 0;
    for (int i = 0; i < 4; i++) {
        const EdTyre& t = *tyre[i]; std::string c = C[i];
        rec.add("Fz_" + c, t.Fz, "N"); rec.add("Fx_" + c, t.Fx, "N"); rec.add("Fy_" + c, t.Fy, "N"); rec.add("Mz_" + c, t.Mz, "Nm");
        rec.add("slip_angle_" + c, t.alpha * ed::RAD, "deg"); rec.add("slip_ratio_" + c, t.kappa, "-"); rec.add("camber_" + c, t.camber * ed::RAD, "deg");
        rec.add("wheel_steer_" + c, WheelSteer(i) * ed::RAD, "deg"); rec.add("travel_" + c, Travel(i) * 1000, "mm"); rec.add("travel_rate_" + c, TravelRate(i), "m/s");
        rec.add("drive_torque_" + c, driveT[i], "Nm"); rec.add("brake_torque_" + c, brakeT[i], "Nm");
        rec.add("mu_used_" + c, t.Fz > 10 ? std::sqrt(t.Fx * t.Fx + t.Fy * t.Fy) / t.Fz : 0, "-");
        rec.add("wheel_speed_" + c, t.omega * M.Rw[i] * 3.6, "km/h");
        rec.add("camber_body_" + c, WheelCamberBody(i) * ed::RAD, "deg");
        rec.add("tyre_deflection_" + c, t.contact ? (t.GetDeflection()) * 1000 : 0, "mm");
        rec.add("bump_stop_" + c, stopForce[i], "N"); rec.add("arb_force_" + c, arbForce[i], "N");
        LinkLoads L = Loads(i);
        rec.add("load_uwb_front_" + c, L.uf, "N"); rec.add("load_uwb_rear_" + c, L.ur, "N");
        rec.add("load_lwb_front_" + c, L.lf, "N"); rec.add("load_lwb_rear_" + c, L.lr, "N");
        rec.add("load_toe_link_" + c, L.toe, "N"); rec.add("load_rod_" + c, L.rod, "N");
        rec.add("load_upper_ball_joint_" + c, L.ubj, "N"); rec.add("load_lower_ball_joint_" + c, L.lbj, "N");
        rec.add("load_rocker_pivot_" + c, L.rocker, "N");
        fzSum[i / 2] += t.Fz;
    }
    ltf = 0.5 * (tyre[1]->Fz - tyre[0]->Fz); ltr = 0.5 * (tyre[3]->Fz - tyre[2]->Fz);
    for (int a = 0; a < 2; a++) {
        bool corner = G.ax[a].cornerSprings; const char* an = a == 0 ? "front" : "rear";
        for (int e = 0; e < 2; e++) {
            std::string el = std::string(an) + (corner ? (e == 0 ? "_left_spring" : "_right_spring") : (e == 0 ? "_heave" : "_roll"));
            double L = ElementLength(a, e);
            rec.add(el + "_length", L * 1000, "mm"); rec.add(el + "_velocity", ElementVelocity(a, e), "m/s");
            rec.add(el + "_force", ElementForce(a, e), "N"); rec.add(el + "_damper_force", DamperForce(a, e), "N");
            rec.add(el + "_position", M.L0[a][e] - L * 1000, "mm");
        }
    }
    double tot = M.M * ed::G;
    rec.add("lltd_front", std::fabs(ltf + ltr) > 0.05 * tot ? ltf / (ltf + ltr) : std::nan(""), "-");
    rec.add("power_mech", powerMech / 1000, "kW"); rec.add("energy_mech", energy / 3.6e6, "kWh");
    rec.add("drag", aeroDrag, "N"); rec.add("downforce", aeroDown, "N");
    rec.add("ride_height_front", aeroFrontRH, "mm"); rec.add("ride_height_rear", aeroRearRH, "mm");
    rec.add("ride_height_change_front", aeroFrontRH - M.AeroRefFront, "mm"); rec.add("ride_height_change_rear", aeroRearRH - M.AeroRefRear, "mm");
    rec.add("ClA", aeroC.ClA, "m2"); rec.add("CdA", aeroC.CdA, "m2"); rec.add("aero_balance_front", 100 * aeroC.FrontShare, "%");
    rec.add("axle_load_front", fzSum[0], "N"); rec.add("axle_load_rear", fzSum[1], "N");
}

void EdCar::Describe(std::string& out) const {
    sys->Setup();
    std::ostringstream o; o.precision(6);
    o << "{\"bodies\":[";
    bool first = true; double mt = 0;
    for (auto& b : sys->GetBodies()) {
        if (!first) o << ","; first = false; mt += b->GetMass();
        ChVector3d p = b->GetPos(), I = b->GetInertiaXX();
        o << "{\"name\":\"" << b->GetName() << "\",\"mass\":" << b->GetMass() << ",\"pos\":[" << p.x() << "," << p.y() << "," << p.z() << "],\"inertia\":[" << I.x() << "," << I.y() << "," << I.z() << "]" << (b->IsFixed() ? ",\"fixed\":true" : "") << "}";
    }
    o << "],\"links\":[";
    first = true;
    for (auto& l : sys->GetLinks()) { if (!first) o << ","; first = false; o << "\"" << l->GetName() << "\""; }
    mt -= G.pinionMass;  // the reflected pinion inertia is not mass the car carries
    o << "],\"notes\":[";
    first = true;
    for (int a = 0; a < 2; a++) for (auto& n : susp[a]->notes) { if (!first) o << ","; first = false; o << "\"" << n << "\""; }
    o << "],\"mass_total\":" << mt << ",\"dof\":" << sys->GetNumCoordsVelLevel() - sys->GetNumConstraintsBilateral() << ",\"coords\":" << sys->GetNumCoordsVelLevel() << ",\"constraints\":" << sys->GetNumConstraintsBilateral() << "}";
    out = o.str();
}

}  // namespace edc
