// EastDynamics multibody engine - manoeuvres (static settle, K&C rig, steer inputs, constant radius, straight line,
// kerb strikes, rough road, lap with the path-following driver).
#include "edc_runs.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <sstream>

#include "chrono_thirdparty/rapidjson/document.h"

namespace edc {

static const char* CN[4] = {"FL", "FR", "RL", "RR"};

// ------------------------------------------------------------------ JSON helpers
std::string Summary::str() const {
    std::ostringstream o; o.precision(10); o << "{";
    bool first = true;
    for (auto& kv : nums) { if (!first) o << ","; first = false; o << "\"" << kv.first << "\":"; if (std::isfinite(kv.second)) o << kv.second; else o << "null"; }
    for (auto& kv : arrays) {
        if (!first) o << ","; first = false; o << "\"" << kv.first << "\":[";
        for (size_t i = 0; i < kv.second.size(); i++) { if (i) o << ","; if (std::isfinite(kv.second[i])) o << kv.second[i]; else o << "null"; }
        o << "]";
    }
    for (auto& kv : strs) { if (!first) o << ","; first = false; o << "\"" << kv.first << "\":\"" << kv.second << "\""; }
    o << "}"; return o.str();
}

static double jnum(const rapidjson::Value& o, const char* k, double d) { return o.IsObject() && o.HasMember(k) && o[k].IsNumber() ? o[k].GetDouble() : d; }
static bool jbool(const rapidjson::Value& o, const char* k, bool d) { return o.IsObject() && o.HasMember(k) && o[k].IsBool() ? o[k].GetBool() : d; }
static std::string jstr(const rapidjson::Value& o, const char* k, const std::string& d) { return o.IsObject() && o.HasMember(k) && o[k].IsString() ? o[k].GetString() : d; }
static std::vector<double> jarr(const rapidjson::Value& o, const char* k) {
    std::vector<double> v; if (!o.IsObject() || !o.HasMember(k) || !o[k].IsArray()) return v;
    for (auto& e : o[k].GetArray()) v.push_back(e.IsNumber() ? e.GetDouble() : 0); return v;
}

static Kerb parseKerb(const rapidjson::Value& k) {
    Kerb kb; kb.x0 = jnum(k, "x0", 0); kb.y0 = jnum(k, "y0", 0); kb.psi = jnum(k, "psi_deg", 0) / ed::RAD; kb.length = jnum(k, "length", 1.0);
    kb.n0 = jnum(k, "n0", -0.5); kb.n1 = jnum(k, "n1", 0.5); kb.h = jnum(k, "height_mm", 30) * 1e-3; kb.ramp = jnum(k, "ramp", 0.1); kb.pitch = jnum(k, "pitch", 0.25);
    std::string p = jstr(k, "profile", "trapezoid"); kb.profile = p == "sawtooth" ? 1 : p == "sine" ? 2 : p == "step" ? 3 : 0;
    return kb;
}

void Runner::SetupTerrain(const rapidjson::Value& spec) {
    car.terrain = chrono_types::make_shared<EdTerrain>();
    auto& T = *car.terrain;
    T.baseGrip = jnum(spec, "grip", 1.0);
    if (jbool(spec, "pads", false)) UsePads();
    if (spec.HasMember("terrain") && spec["terrain"].IsObject()) {
        const auto& t = spec["terrain"];
        if (t.HasMember("kerbs") && t["kerbs"].IsArray()) for (auto& k : t["kerbs"].GetArray()) T.kerbs.push_back(parseKerb(k));
        if (t.HasMember("grip_patches") && t["grip_patches"].IsArray())
            for (auto& g : t["grip_patches"].GetArray()) T.grip.push_back({jnum(g, "x0", 0), jnum(g, "y0", -10), jnum(g, "x1", 0), jnum(g, "y1", 10), jnum(g, "factor", 1)});
        if (t.HasMember("grid") && t["grid"].IsObject()) {
            const auto& g = t["grid"]; T.gnx = (int)jnum(g, "nx", 0); T.gny = (int)jnum(g, "ny", 0); T.gx0 = jnum(g, "x0", 0); T.gy0 = jnum(g, "y0", 0);
            T.gdx = jnum(g, "dx", 1); T.gdy = jnum(g, "dy", 1); T.grid = jarr(g, "z");
            for (auto& z : T.grid) z *= 1e-3;  // mm
            if ((int)T.grid.size() != T.gnx * T.gny) { T.gnx = T.gny = 0; T.grid.clear(); }
        }
    }
}

void Runner::UsePads() {
    car.terrain->pads = true;
    for (int i = 0; i < 4; i++) { const CornerGeom& c = car.G.ax[i / 2].c[i % 2]; car.terrain->padAt[i] = c.contact; car.terrain->padZ[i] = 0; }
}

bool Runner::Tick(double frac) {
    if (stop) return false;
    if (!progress) return true;
    if (frac - lastProgress < 0.01 && frac < 1) return true;
    lastProgress = frac;
    return progress(frac, user) == 0;
}

void Runner::Sample(double s, double n) {
    car.Record(rec, s, n);
    if (!sample || stop) return;
    size_t nc = rec.cols.size();
    if (nc != liveCols) {  // channels are added on the first row (and by some runs later): rebuild the name list
        liveNames.clear();
        for (size_t j = 0; j < nc; j++) { if (j) liveNames += '\n'; liveNames += rec.names[j]; }
        liveCols = nc;
    }
    liveRow.resize(nc);
    for (size_t j = 0; j < nc; j++) liveRow[j] = rec.cols[j].empty() ? std::nan("") : rec.cols[j].back();
    if (sample(liveRow.data(), (int)nc, liveNames.c_str(), user) != 0) stop = true;
}

double Runner::Dt(const rapidjson::Value& spec) const { return jnum(spec, "dt", car.G.dt); }
int Runner::Every(const rapidjson::Value& spec, double dt) const { double hz = jnum(spec, "sample_hz", 100); return std::max(1, (int)std::lround(1.0 / (hz * dt))); }

// speed hold (PI on speed) for open-loop steering tests
struct SpeedHold {
    double target = 0, integ = 0, kp = 0.6, ki = 0.8;
    void apply(EdCar& car, double dt) {
        double X, Y, psi, u, v, r; car.ChassisState(X, Y, psi, u, v, r);
        double e = target - u; integ = ed::clamp(integ + e * dt, -1.5, 1.5);
        double c = kp * e + ki * integ;
        car.ctl.Throttle = ed::clamp(c, 0, 1); car.ctl.Brake = ed::clamp(-0.3 * c, 0, 1);
    }
};

// ------------------------------------------------------------------ static settle
int Runner::Settle(const rapidjson::Value& spec, Summary& out) {
    double dt = Dt(spec), T = jnum(spec, "time", 2.0); int every = Every(spec, dt);
    SetupTerrain(spec);
    car.Build(0, 0, 0, 0, jbool(spec, "fixed", false));
    car.ctl = ed_controls{}; car.ctl.Brake = 1;
    int n = (int)std::ceil(T / dt);
    for (int k = 0; k < n; k++) {
        car.Step(dt);
        if (k % every == 0) Sample();
        if (!Tick((double)k / n)) return 2;
    }
    Sample();
    double sumFz = 0;
    for (int i = 0; i < 4; i++) {
        std::string c = CN[i];
        out.nums["Fz_" + c] = car.tyre[i]->Fz; sumFz += car.tyre[i]->Fz;
        out.nums["Fz_15dof_" + c] = car.M.Fz0[i];
        out.nums["travel_" + c] = car.Travel(i) * 1000;
        out.nums["camber_" + c] = car.tyre[i]->camber * ed::RAD;
        out.nums["toe_" + c] = car.WheelSteer(i) * ed::RAD;
        LinkLoads L = car.Loads(i);
        out.nums["load_rod_" + c] = L.rod; out.nums["load_toe_link_" + c] = L.toe;
        out.nums["load_uwb_front_" + c] = L.uf; out.nums["load_uwb_rear_" + c] = L.ur; out.nums["load_lwb_front_" + c] = L.lf; out.nums["load_lwb_rear_" + c] = L.lr;
    }
    for (int a = 0; a < 2; a++) for (int e = 0; e < 2; e++) {
        std::string k = std::string(a == 0 ? "front" : "rear") + (e == 0 ? "_e0" : "_e1");
        out.nums["element_length_" + k] = car.ElementLength(a, e) * 1000; out.nums["element_L0_" + k] = car.M.L0[a][e];
        out.nums["element_force_" + k] = car.ElementForce(a, e); out.nums["element_preload_" + k] = car.M.Preload[a][e];
    }
    out.nums["total_weight_N"] = car.M.M * ed::G; out.nums["sum_Fz_N"] = sumFz;
    out.nums["ride_height_change_front"] = car.RideHeightChange(true) * 1000; out.nums["ride_height_change_rear"] = car.RideHeightChange(false) * 1000;
    out.nums["roll_deg"] = car.Roll() * ed::RAD; out.nums["pitch_deg"] = car.Pitch() * ed::RAD;
    return 0;
}

// ------------------------------------------------------------------ K&C rig
// The chassis is held at its design pose; each tyre stands on a pad (no friction: the pads float, as on a K&C rig).
// Tests: heave (pads together), roll (pads opposite), steer (rack), lateral / longitudinal force and aligning moment
// at the contact patches (wheels held for the longitudinal test). Each point is ramped and held until it settles.
int Runner::KandC(const rapidjson::Value& spec, Summary& out) {
    double dt = Dt(spec); double settle = jnum(spec, "settle_s", 0.3); int np = std::max(3, (int)jnum(spec, "points", 21)) | 1;
    double heave = jnum(spec, "heave_mm", 30) * 1e-3, rollDeg = jnum(spec, "roll_deg", 2.0), force = jnum(spec, "force_N", 1000), mz = jnum(spec, "moment_Nm", 100);
    double rackMax = jnum(spec, "rack_mm", car.M.MaxRack > 0 ? car.M.MaxRack : 30);
    std::vector<std::string> tests;
    if (spec.HasMember("tests") && spec["tests"].IsArray()) for (auto& t : spec["tests"].GetArray()) tests.push_back(t.GetString());
    if (tests.empty()) tests = {"heave", "roll", "steer", "lateral", "longitudinal", "aligning", "traction"};
    car.terrain = chrono_types::make_shared<EdTerrain>();
    UsePads();
    car.Build(0, 0, 0, 0, true);
    car.LockWheels(true); car.ctl = ed_controls{};
    // static: let the tyres take the static loads first
    for (int k = 0; k < (int)(0.6 / dt); k++) car.Step(dt);
    int total = (int)tests.size() * np, done = 0;
    double trackF = car.G.ax[0].c[0].contact.y() - car.G.ax[0].c[1].contact.y(), trackR = car.G.ax[1].c[0].contact.y() - car.G.ax[1].c[1].contact.y();
    auto hold = [&](std::function<void(double)> set, double from, double to) {
        int n = (int)std::ceil(settle / dt), nr = n / 2;
        for (int k = 0; k < n; k++) { double f = k < nr ? 0.5 * (1 - std::cos(CH_PI * (k + 1) / nr)) : 1; set(from + (to - from) * f); car.Step(dt); }
    };
    for (auto& test : tests) {
        int code = test == "heave" ? 0 : test == "roll" ? 1 : test == "steer" ? 2 : test == "lateral" ? 3 : test == "longitudinal" ? 4 : test == "aligning" ? 5 : test == "traction" ? 6 : -1;
        if (code < 0) continue;
        if (code == 2 && !car.steering) continue;
        std::vector<double> xs(np);
        for (int p = 0; p < np; p++) xs[p] = -1 + 2.0 * p / (np - 1);
        // order: 0 -> +1 -> -1 -> 0 is the usual rig sweep; we sample a monotonic sweep from -1 to +1 after going to -1
        double prev = 0;
        auto setter = [&](double v) {
            for (int i = 0; i < 4; i++) { car.terrain->padZ[i] = 0; car.rigForce[i] = VNULL; car.rigMz[i] = 0; car.extraTorque[i] = 0; car.extraDrive[i] = 0; }
            car.ctl.Rack = 0; car.ctl.RackRate = 0;
            switch (code) {
                case 0: for (int i = 0; i < 4; i++) car.terrain->padZ[i] = v * heave; break;
                case 1: {
                    double t = std::tan(v * rollDeg / ed::RAD);
                    car.terrain->padZ[0] = 0.5 * trackF * t; car.terrain->padZ[1] = -0.5 * trackF * t;
                    car.terrain->padZ[2] = 0.5 * trackR * t; car.terrain->padZ[3] = -0.5 * trackR * t;
                    break;
                }
                case 2: car.ctl.Rack = v * rackMax; break;
                case 3: for (int i = 0; i < 4; i++) car.rigForce[i] = ChVector3d(0, v * force, 0); break;
                case 4: for (int i = 0; i < 4; i++) car.rigForce[i] = ChVector3d(v * force, 0, 0); break;  // braking when v < 0 (wheels held)
                case 5: for (int i = 0; i < 4; i++) car.rigMz[i] = v * mz; break;
                case 6: {  // traction: the drive torque path (hub: at the contact patch; inboard: through the half shaft)
                    for (int i = 0; i < 4; i++) if (car.M.Driven[i]) car.extraDrive[i] = v * force * car.M.Rw[i];
                    break;
                }
            }
        };
        if (code == 6) car.LockWheels(false);
        // floating pads (and turntables) as on a K&C rig: the tyre carries only the vertical load, so the kinematic
        // sweeps are not loaded by tyre scrub, and the applied loads go in at the contact patch alone. The traction
        // test drives the wheels against the pads, so the tyre's longitudinal grip stays on for it.
        car.terrain->padsFloat = code != 6;
        hold(setter, prev, -1); prev = -1;
        for (int p = 0; p < np; p++) {
            hold(setter, prev, xs[p]); prev = xs[p];
            if (code == 6) {  // hold the wheels at the pads: the traction reacts at the contact (the tyre slips, so re-centre)
            }
            rec.add("test", code, "-"); rec.add("input", xs[p], "-");
            double inputPhys = code == 0 ? xs[p] * heave * 1000 : code == 1 ? xs[p] * rollDeg : code == 2 ? xs[p] * rackMax : code == 5 ? xs[p] * mz : xs[p] * force;
            rec.add("input_value", inputPhys, code == 0 ? "mm" : code == 1 ? "deg" : code == 2 ? "mm" : code == 5 ? "Nm" : "N");
            for (int i = 0; i < 4; i++) {
                std::string c = CN[i];
                rec.add("pad_z_" + c, car.terrain->padZ[i] * 1000, "mm");
                auto sp = car.susp[i / 2]->GetSpindle(i % 2 == 0 ? LEFT : RIGHT);
                ChVector3d wc = sp->GetPos();
                rec.add("wheel_centre_x_" + c, wc.x() * 1000, "mm"); rec.add("wheel_centre_y_" + c, wc.y() * 1000, "mm"); rec.add("wheel_centre_z_" + c, wc.z() * 1000, "mm");
                ChVector3d cp = car.tyre[i]->contact ? car.tyre[i]->cpos : wc;
                rec.add("contact_x_" + c, cp.x() * 1000, "mm"); rec.add("contact_y_" + c, cp.y() * 1000, "mm");
            }
            Sample();
            done++;
            if (!Tick((double)done / total)) return 2;
        }
        hold(setter, prev, 0);
        car.LockWheels(true);
    }
    for (int i = 0; i < 4; i++) { car.terrain->padZ[i] = 0; car.rigForce[i] = VNULL; car.rigMz[i] = 0; car.extraTorque[i] = 0; car.extraDrive[i] = 0; }
    // gradients about zero (central differences over the middle third of each sweep)
    auto col = [&](const std::string& k) { return rec.col(k); };
    const auto* T = col("test"); const auto* IN = col("input_value");
    if (!T || !IN) return 0;
    auto slope = [&](int code, const std::string& yk, const std::string& xk) {
        const auto* Y = col(yk); const auto* X = xk.empty() ? IN : col(xk);
        if (!Y || !X) return std::nan("");
        double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
        double xmax = 0; for (size_t r = 0; r < T->size(); r++) if ((int)(*T)[r] == code) xmax = std::max(xmax, std::fabs((*IN)[r]));
        for (size_t r = 0; r < T->size(); r++) {
            if ((int)(*T)[r] != code || std::fabs((*IN)[r]) > 0.51 * xmax + 1e-12) continue;
            double x = (*X)[r], y = (*Y)[r]; sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
        }
        double d = n * sxx - sx * sx; return n >= 2 && std::fabs(d) > 1e-18 ? (n * sxy - sx * sy) / d : std::nan("");
    };
    for (int i = 0; i < 4; i++) {
        std::string c = CN[i];
        out.nums["camber_gain_" + c] = slope(0, "camber_body_" + c, "travel_" + c);          // deg / mm
        out.nums["bump_steer_" + c] = slope(0, "wheel_steer_" + c, "travel_" + c);           // deg / mm
        out.nums["wheel_rate_" + c] = -slope(0, "Fz_" + c, "travel_" + c) * -1;               // N / mm (load per travel)
        out.nums["ride_rate_" + c] = slope(0, "Fz_" + c, "pad_z_" + c);                       // N / mm (with the tyre)
        out.nums["track_change_" + c] = slope(0, "contact_y_" + c, "travel_" + c);            // mm / mm
        out.nums["wheelbase_change_" + c] = slope(0, "wheel_centre_x_" + c, "travel_" + c);   // mm / mm
        out.nums["roll_camber_" + c] = slope(1, "camber_body_" + c, "");                      // deg / deg of roll
        out.nums["roll_steer_" + c] = slope(1, "wheel_steer_" + c, "");                       // deg / deg
        out.nums["steer_gain_" + c] = slope(2, "wheel_steer_" + c, "");                       // deg / mm rack
        out.nums["camber_compliance_lat_" + c] = slope(3, "camber_body_" + c, "") * 1000;     // deg / kN
        out.nums["toe_compliance_lat_" + c] = slope(3, "wheel_steer_" + c, "") * 1000;        // deg / kN
        out.nums["lateral_compliance_" + c] = slope(3, "contact_y_" + c, "") * 1000;          // mm / kN
        out.nums["toe_compliance_long_" + c] = slope(4, "wheel_steer_" + c, "") * 1000;       // deg / kN (braking +)
        out.nums["long_compliance_" + c] = slope(4, "wheel_centre_x_" + c, "") * 1000;        // mm / kN
        out.nums["jacking_brake_" + c] = slope(4, "Fz_" + c, "");                             // N / N
        out.nums["toe_compliance_mz_" + c] = slope(5, "wheel_steer_" + c, "") * 100;          // deg / 100 N m
        out.nums["jacking_traction_" + c] = slope(6, "Fz_" + c, "");                          // N / N
    }
    // anti features from the jacking coefficients: anti-dive (front, braking), anti-lift (rear, braking), anti-squat
    double L = car.frontAxleX - car.rearAxleX, h = car.M.CgZ * 1e-3;
    auto avg = [&](const std::string& a, const std::string& b) { return 0.5 * (out.nums[a] + out.nums[b]); };
    out.nums["anti_dive_pct"] = -avg("jacking_brake_FL", "jacking_brake_FR") * L / h * 100;
    out.nums["anti_lift_pct"] = avg("jacking_brake_RL", "jacking_brake_RR") * L / h * 100;
    out.nums["anti_squat_pct"] = avg("jacking_traction_RL", "jacking_traction_RR") * L / h * 100;
    // roll stiffness per axle: moment of the pad loads about the axle centre per degree of (ground) roll
    {
        const auto* Fl = col("Fz_FL"); const auto* Fr = col("Fz_FR"); const auto* Rl = col("Fz_RL"); const auto* Rr = col("Fz_RR");
        if (Fl && Fr && Rl && Rr) {
            std::vector<double> mf(T->size()), mr(T->size());
            for (size_t r = 0; r < T->size(); r++) { mf[r] = 0.5 * trackF * ((*Fl)[r] - (*Fr)[r]); mr[r] = 0.5 * trackR * ((*Rl)[r] - (*Rr)[r]); }
            rec.cols.push_back(mf); rec.names.push_back("roll_moment_front"); rec.units.push_back("Nm"); rec.idx["roll_moment_front"] = (int)rec.names.size() - 1;
            rec.cols.push_back(mr); rec.names.push_back("roll_moment_rear"); rec.units.push_back("Nm"); rec.idx["roll_moment_rear"] = (int)rec.names.size() - 1;
            out.nums["roll_stiffness_front"] = slope(1, "roll_moment_front", "");  // N m / deg
            out.nums["roll_stiffness_rear"] = slope(1, "roll_moment_rear", "");
            double kf = out.nums["roll_stiffness_front"], kr = out.nums["roll_stiffness_rear"];
            out.nums["roll_stiffness_distribution_front"] = kf / (kf + kr);
        }
    }
    // steering: ratio and Ackermann at full rack
    if (car.steering) {
        int sa = car.veh->steeredAxle; int iL = 2 * sa, iR = iL + 1;
        double sl = out.nums[std::string("steer_gain_") + CN[iL]], sr = out.nums[std::string("steer_gain_") + CN[iR]];
        double rackPerRev = car.M.RackRp * 2 * CH_PI * 1000;  // mm per steering wheel revolution
        double wheelPerSw = 0.5 * (sl + sr) * rackPerRev / 360;  // deg of road wheel per deg of steering wheel
        out.nums["steering_ratio"] = std::fabs(wheelPerSw) > 1e-9 ? 1 / wheelPerSw : std::nan("");
    }
    out.nums["points"] = np;
    return 0;
}

// ------------------------------------------------------------------ open-loop steering tests
static double rackFromSpec(const EdCar& car, const rapidjson::Value& spec, const char* rackKey, const char* swaKey, double dflt) {
    if (spec.HasMember(rackKey)) return jnum(spec, rackKey, dflt);
    if (spec.HasMember(swaKey)) return jnum(spec, swaKey, 0) / 360.0 * car.M.RackRp * 2 * CH_PI * 1000;  // steering wheel deg -> rack mm
    return dflt;
}

int Runner::SteerTest(const rapidjson::Value& spec, Summary& out, int kind) {
    double dt = Dt(spec); int every = Every(spec, dt);
    double v = jnum(spec, "speed_kmh", 50) / 3.6;
    double amp = rackFromSpec(car, spec, "rack_mm", "steer_wheel_deg", 5);
    double t0 = jnum(spec, "t_start", 1.0), ramp = jnum(spec, "ramp_s", 0.15), dur = jnum(spec, "duration", kind == 2 ? 22 : 5);
    double f = jnum(spec, "freq_hz", 0.5), f0 = jnum(spec, "f0_hz", 0.2), f1 = jnum(spec, "f1_hz", 4.0);
    int cycles = (int)jnum(spec, "cycles", 1); bool dwell = jbool(spec, "dwell", false);
    SetupTerrain(spec);
    car.Build(0, 0, 0, v, false);
    SpeedHold hold; hold.target = v;
    int n = (int)std::ceil((dur + t0) / dt);
    double phase = 0;
    std::vector<double> tIn, uIn, rOut, ayOut, betaOut, rollOut;
    for (int k = 0; k < n; k++) {
        double t = car.Time(), cmd = 0, rate = 0;
        if (t > t0) {
            double tt = t - t0;
            if (kind == 0) {  // step
                double x = std::min(1.0, tt / std::max(1e-3, ramp)); cmd = amp * x; rate = tt < ramp ? amp / ramp : 0;
            } else if (kind == 1) {  // sine (optionally with dwell at the second peak: sine with dwell, FMVSS 126 style)
                double T = 1 / f, end = cycles * T;
                if (dwell) {
                    if (tt < 0.75 * T) { cmd = amp * std::sin(2 * CH_PI * f * tt); rate = amp * 2 * CH_PI * f * std::cos(2 * CH_PI * f * tt); }
                    else if (tt < 0.75 * T + 0.5) cmd = -amp;
                    else if (tt < T + 0.5) { double s = tt - 0.5; cmd = amp * std::sin(2 * CH_PI * f * s); rate = amp * 2 * CH_PI * f * std::cos(2 * CH_PI * f * s); }
                } else if (tt < end) { cmd = amp * std::sin(2 * CH_PI * f * tt); rate = amp * 2 * CH_PI * f * std::cos(2 * CH_PI * f * tt); }
            } else {  // linear chirp f0 -> f1 over the duration
                double fr = f0 + (f1 - f0) * tt / dur; phase += 2 * CH_PI * fr * dt;
                cmd = tt < dur ? amp * std::sin(phase) : 0; rate = amp * 2 * CH_PI * fr * std::cos(phase);
            }
        }
        car.ctl.Rack = cmd; car.ctl.RackRate = rate;
        hold.apply(car, dt);
        car.Step(dt);
        if (k % every == 0) {
            Sample();
            if (kind == 2 && t > t0) {
                double X, Y, psi, u, vv, r; car.ChassisState(X, Y, psi, u, vv, r);
                tIn.push_back(t - t0); uIn.push_back(cmd); rOut.push_back(r * ed::RAD); ayOut.push_back(car.LocalAccel().y() / ed::G);
                betaOut.push_back(ed::Atan2(vv, ed::mx(std::fabs(u), 0.1)) * ed::RAD); rollOut.push_back(car.Roll() * ed::RAD);
            }
        }
        if (!Tick((double)k / n)) return 2;
    }
    const auto* R = rec.col("yaw_rate"); const auto* AY = rec.col("ay"); const auto* TT = rec.col("time"); const auto* B = rec.col("body_slip");
    const auto* RO = rec.col("roll");
    if (kind == 0 && R && TT) {
        // steady state over the last second; response time to 90 % of it after 50 % of the steer input
        size_t N = TT->size(); double ss = 0, ssay = 0, ssb = 0, ssroll = 0; int m = 0;
        for (size_t r = 0; r < N; r++) if ((*TT)[r] > TT->back() - 1.0) { ss += (*R)[r]; ssay += (*AY)[r]; ssb += (*B)[r]; ssroll += (*RO)[r]; m++; }
        ss /= std::max(1, m); ssay /= std::max(1, m); ssb /= std::max(1, m); ssroll /= std::max(1, m);
        double t50 = t0 + 0.5 * ramp, t90 = std::nan(""), peak = 0, tpk = std::nan("");
        for (size_t r = 0; r < N; r++) {
            if ((*TT)[r] < t0) continue;
            if (std::isnan(t90) && std::fabs((*R)[r]) >= 0.9 * std::fabs(ss)) t90 = (*TT)[r];
            if (std::fabs((*R)[r]) > std::fabs(peak)) { peak = (*R)[r]; tpk = (*TT)[r]; }
        }
        out.nums["yaw_rate_ss"] = ss; out.nums["ay_ss"] = ssay; out.nums["body_slip_ss"] = ssb; out.nums["roll_ss"] = ssroll;
        out.nums["yaw_rate_response_time"] = t90 - t50; out.nums["yaw_rate_peak"] = peak; out.nums["yaw_rate_peak_time"] = tpk - t50;
        out.nums["yaw_rate_overshoot_pct"] = std::fabs(ss) > 1e-6 ? 100 * (std::fabs(peak) / std::fabs(ss) - 1) : std::nan("");
        out.nums["yaw_rate_gain"] = std::fabs(amp) > 1e-9 ? ss / amp : std::nan("");  // deg/s per mm of rack
        out.nums["roll_gradient"] = std::fabs(ssay) > 1e-6 ? ssroll / ssay : std::nan("");  // deg / g
    }
    if (kind == 1 && R) {
        double mx = 0, mxay = 0; for (size_t r = 0; r < R->size(); r++) { mx = std::max(mx, std::fabs((*R)[r])); mxay = std::max(mxay, std::fabs((*AY)[r])); }
        out.nums["yaw_rate_max"] = mx; out.nums["ay_max"] = mxay;
        if (dwell && TT) {
            // yaw rate 1.0 s and 1.75 s after the end of the steer (ratios to the peak, FMVSS 126 style stability metric)
            double tEnd = t0 + 1 / f + 0.5, y1 = 0, y175 = 0;
            for (size_t r = 0; r < TT->size(); r++) { if ((*TT)[r] <= tEnd + 1.0) y1 = (*R)[r]; if ((*TT)[r] <= tEnd + 1.75) y175 = (*R)[r]; }
            out.nums["yaw_ratio_1s_pct"] = mx > 0 ? 100 * std::fabs(y1) / mx : std::nan(""); out.nums["yaw_ratio_175s_pct"] = mx > 0 ? 100 * std::fabs(y175) / mx : std::nan("");
        }
    }
    if (kind == 2 && !tIn.empty()) {
        // frequency response H(f) = Y(f) / U(f), single-window DFT at log-spaced frequencies inside the sweep
        std::vector<double> fr, gR, pR, gAy, pAy, gB, pB, gRoll, pRoll;
        int nf = 30;
        for (int j = 0; j < nf; j++) {
            double fq = f0 * std::pow(f1 / f0, (j + 0.5) / nf);
            std::complex<double> U(0, 0), Yr(0, 0), Ya(0, 0), Yb(0, 0), Yro(0, 0);
            for (size_t r = 0; r < tIn.size(); r++) {
                // Hann window around where the chirp passes fq (+- 25 % of the sweep)
                double tc = (fq - f0) / (f1 - f0) * dur, w = std::fabs(tIn[r] - tc) / (0.25 * dur);
                if (w >= 1) continue; double win = 0.5 * (1 + std::cos(CH_PI * w));
                std::complex<double> e = std::polar(win, -2 * CH_PI * fq * tIn[r]);
                U += uIn[r] * e; Yr += rOut[r] * e; Ya += ayOut[r] * e; Yb += betaOut[r] * e; Yro += rollOut[r] * e;
            }
            if (std::abs(U) < 1e-12) continue;
            auto H1 = Yr / U, H2 = Ya / U, H3 = Yb / U, H4 = Yro / U;
            fr.push_back(fq); gR.push_back(std::abs(H1)); pR.push_back(std::arg(H1) * ed::RAD); gAy.push_back(std::abs(H2)); pAy.push_back(std::arg(H2) * ed::RAD);
            gB.push_back(std::abs(H3)); pB.push_back(std::arg(H3) * ed::RAD); gRoll.push_back(std::abs(H4)); pRoll.push_back(std::arg(H4) * ed::RAD);
        }
        out.arrays["freq_hz"] = fr; out.arrays["yaw_rate_gain"] = gR; out.arrays["yaw_rate_phase_deg"] = pR;
        out.arrays["ay_gain"] = gAy; out.arrays["ay_phase_deg"] = pAy; out.arrays["body_slip_gain"] = gB; out.arrays["body_slip_phase_deg"] = pB;
        out.arrays["roll_gain"] = gRoll; out.arrays["roll_phase_deg"] = pRoll;
        // yaw-rate bandwidth (-3 dB of the low-frequency gain) and the frequency of the yaw-rate resonance
        if (!gR.empty()) {
            double g0 = gR[0], bw = std::nan(""), fpk = fr[0], gpk = 0;
            for (size_t j = 0; j < gR.size(); j++) { if (gR[j] > gpk) { gpk = gR[j]; fpk = fr[j]; } if (std::isnan(bw) && gR[j] < g0 / std::sqrt(2.0)) bw = fr[j]; }
            out.nums["yaw_rate_bandwidth_hz"] = bw; out.nums["yaw_rate_peak_hz"] = fpk; out.nums["yaw_rate_peak_gain_ratio"] = gpk / g0;
            double ph = std::nan(""); for (size_t j = 0; j < fr.size(); j++) if (fr[j] >= 1.0) { ph = pR[j]; break; }
            out.nums["yaw_rate_phase_1hz_deg"] = ph;
        }
    }
    return 0;
}

// ------------------------------------------------------------------ path following (constant radius, straight, lap, kerb)
static void buildTrack(ed::Track& tr, const std::vector<double>& x, const std::vector<double>& y, bool closed) {
    int n = (int)x.size(); tr.X = x; tr.Y = y; tr.N = n; tr.Closed = closed; tr.S.assign(n, 0); tr.Psi.assign(n, 0); tr.K.assign(n, 0);
    double L = 0;
    for (int i = 1; i < n; i++) { L += std::hypot(x[i] - x[i - 1], y[i] - y[i - 1]); tr.S[i] = L; }
    if (closed) L += std::hypot(x[0] - x[n - 1], y[0] - y[n - 1]);
    tr.Length = L;
    for (int i = 0; i < n; i++) {
        int a = closed ? (i - 1 + n) % n : std::max(0, i - 1), b = closed ? (i + 1) % n : std::min(n - 1, i + 1);
        tr.Psi[i] = std::atan2(y[b] - y[a], x[b] - x[a]);
    }
    for (int i = 0; i < n; i++) {
        int a = closed ? (i - 1 + n) % n : std::max(0, i - 1), b = closed ? (i + 1) % n : std::min(n - 1, i + 1);
        double d = tr.Psi[b] - tr.Psi[a]; while (d > CH_PI) d -= 2 * CH_PI; while (d < -CH_PI) d += 2 * CH_PI;
        double ds = std::hypot(x[b] - x[a], y[b] - y[a]); tr.K[i] = ds > 1e-9 ? d / ds : 0;
    }
}

int Runner::Follow(const rapidjson::Value& spec, Summary& out, const ed::Track& track, std::vector<double> vref, std::vector<double> aref, double sStart,
                   double vStart, double maxTime, bool timeLap, double sEnd) {
    double dt = Dt(spec); int every = Every(spec, dt);
    ed::Driver drv; drv.m = &car.M; drv.path = &track; drv.vRef = vref; drv.aRef = aref; drv.localScale.assign(track.N, 1.0);
    drv.wheelbase = car.frontAxleX - car.rearAxleX;
    if (spec.HasMember("driver") && spec["driver"].IsObject()) {
        const auto& d = spec["driver"];
        drv.previewTime = jnum(d, "preview_time", drv.previewTime); drv.lateralGain = jnum(d, "lateral_gain", drv.lateralGain); drv.headingGain = jnum(d, "heading_gain", drv.headingGain);
        drv.speedGain = jnum(d, "speed_gain", drv.speedGain); drv.yawRateGain = jnum(d, "yaw_rate_gain", drv.yawRateGain); drv.speedScale = jnum(d, "speed_scale", 1.0);
    }
    double x0 = track.XAt(sStart), y0 = track.YAt(sStart), p0 = track.PsiAt(sStart);
    car.Build(x0, y0, p0, vStart, false);
    ed::DriverState st{}; st.sGuess = sStart;
    double xs[ED_STATE_N];
    double driverDt = std::max(dt, 1e-3); int driverEvery = std::max(1, (int)std::lround(driverDt / dt));
    int n = (int)std::ceil(maxTime / dt);
    double sPrev = sStart, tLapStart = timeLap ? std::nan("") : 0, lapTime = std::nan(""), dist = 0;
    double maxAy = 0, maxAx = 0, minAx = 0, maxN = 0, sumV = 0; int cnt = 0; bool started = !timeLap;
    std::map<std::string, double> peak;
    for (int k = 0; k < n; k++) {
        if (k % driverEvery == 0) {
            car.DriverState(xs);
            ed_controls c = drv.Update(st, xs, driverDt);
            car.ctl = c;
        }
        car.Step(dt);
        double s = st.CurS;
        double ds = s - sPrev; if (track.Closed) { if (ds < -0.5 * track.Length) ds += track.Length; if (ds > 0.5 * track.Length) ds -= track.Length; }
        dist += ds; sPrev = s;
        if (timeLap && !started && dist >= track.Length - sStart) { started = true; tLapStart = car.Time(); dist -= track.Length - sStart; }
        if (started) {
            ChVector3d a = car.LocalAccel();
            maxAy = std::max(maxAy, std::fabs(a.y()) / ed::G); maxAx = std::max(maxAx, a.x() / ed::G); minAx = std::min(minAx, a.x() / ed::G);
            maxN = std::max(maxN, std::fabs(st.CurN));
            double X, Y, psi, u, v, r; car.ChassisState(X, Y, psi, u, v, r); sumV += u; cnt++;
            if (k % every == 0) Sample(s, st.CurN);
            bool finished = timeLap ? dist >= track.Length - 1e-6 : (track.Closed ? dist >= sEnd : s >= sEnd - 0.05);
            if (finished) { lapTime = car.Time() - tLapStart; break; }
        }
        if (!Tick((double)k / n)) return 2;
    }
    out.nums["lap_time"] = lapTime; out.nums["max_ay"] = maxAy; out.nums["max_ax"] = maxAx; out.nums["min_ax"] = minAx;
    out.nums["max_lateral_offset"] = maxN; out.nums["avg_speed_kmh"] = cnt ? sumV / cnt * 3.6 : 0;
    out.nums["energy_mech_kWh"] = car.energy / 3.6e6; out.nums["distance"] = dist;
    return 0;
}

int Runner::ConstantRadius(const rapidjson::Value& spec, Summary& out) {
    double R = jnum(spec, "radius", 8.0), v0 = jnum(spec, "speed_kmh", 30) / 3.6, v1 = jnum(spec, "speed_end_kmh", v0 * 3.6) / 3.6, laps = jnum(spec, "laps", 2);
    bool left = jstr(spec, "direction", "left") == "left";
    int n = 720; std::vector<double> x(n), y(n);
    for (int i = 0; i < n; i++) { double th = 2 * CH_PI * i / n; x[i] = R * std::sin(th); y[i] = left ? R * (1 - std::cos(th)) : -R * (1 - std::cos(th)); }
    ed::Track tr; buildTrack(tr, x, y, true);
    SetupTerrain(spec);
    if (spec.HasMember("road")) { const auto& r = spec["road"]; car.terrain->makeIsoRoad(RoadClass(r), jnum(r, "gd", 0), tr.Length, (int)jnum(r, "seed", 1), 0.6, true); car.terrain->cx = 0; car.terrain->cy = left ? R : -R; car.terrain->cR = R; }
    std::vector<double> vr(n), ar(n, 0);
    // speed ramps with distance over the laps (tracked by lap distance: the driver reads the reference at s)
    for (int i = 0; i < n; i++) vr[i] = v0;
    double total = laps * tr.Length;
    // the speed reference changes over time: run lap by lap, raising the reference
    int lapsI = std::max(1, (int)std::ceil(laps));
    Summary s1;
    double dt = Dt(spec); int every = Every(spec, dt);
    ed::Driver drv; drv.m = &car.M; drv.path = &tr; drv.vRef = vr; drv.aRef = ar; drv.localScale.assign(n, 1.0); drv.wheelbase = car.frontAxleX - car.rearAxleX;
    car.Build(tr.XAt(0), tr.YAt(0), tr.PsiAt(0), v0, false);
    ed::DriverState st{}; st.sGuess = 0; double xs[ED_STATE_N];
    double dist = 0, sPrev = 0; int k = 0; int driverEvery = std::max(1, (int)std::lround(1e-3 / dt));
    double maxTime = total / std::max(1.0, std::min(v0, v1)) * 1.6 + 5;
    int nmax = (int)(maxTime / dt);
    double ayMax = 0;
    std::vector<double> ayS, steerS, rollS, betaS;
    while (dist < total && k < nmax) {
        double frac = dist / total; drv.speedScale = (v0 + (v1 - v0) * frac) / v0;
        if (k % driverEvery == 0) { car.DriverState(xs); car.ctl = drv.Update(st, xs, dt * driverEvery); }
        car.Step(dt);
        double s = st.CurS, ds = s - sPrev; if (ds < -0.5 * tr.Length) ds += tr.Length; dist += ds; sPrev = s;
        if (k % every == 0) {
            Sample(s, st.CurN);
            if (dist > 0.5 * tr.Length) {  // after half a lap the transient of the start has gone
                ChVector3d a = car.LocalAccel(); ayMax = std::max(ayMax, std::fabs(a.y()) / ed::G);
                ayS.push_back(std::fabs(a.y()) / ed::G); steerS.push_back(std::fabs(0.5 * (car.WheelSteer(0) + car.WheelSteer(1))) * ed::RAD);
                rollS.push_back(std::fabs(car.Roll()) * ed::RAD);
                double X, Y, psi, u, v, r; car.ChassisState(X, Y, psi, u, v, r); betaS.push_back(ed::Atan2(v, ed::mx(std::fabs(u), 0.1)) * ed::RAD);
            }
        }
        if (!Tick(dist / total)) return 2;
        k++;
    }
    out.nums["max_ay"] = ayMax; out.nums["distance"] = dist; out.nums["time"] = car.Time();
    auto fit = [&](const std::vector<double>& X, const std::vector<double>& Y) {
        double sx = 0, sy = 0, sxx = 0, sxy = 0; int n2 = (int)X.size(); if (n2 < 3) return std::nan("");
        for (int i = 0; i < n2; i++) { sx += X[i]; sy += Y[i]; sxx += X[i] * X[i]; sxy += X[i] * Y[i]; }
        double d = n2 * sxx - sx * sx; return std::fabs(d) > 1e-12 ? (n2 * sxy - sx * sy) / d : std::nan("");
    };
    if (std::fabs(v1 - v0) > 0.5) {
        out.nums["understeer_gradient_deg_per_g"] = fit(ayS, steerS) - (car.frontAxleX - car.rearAxleX) / R * 0;  // road-wheel steer slope (the Ackermann part is constant at a fixed radius)
        out.nums["roll_gradient_deg_per_g"] = fit(ayS, rollS);
        out.nums["body_slip_gradient_deg_per_g"] = fit(ayS, betaS);
    }
    if (!ayS.empty()) { double m = 0; for (double a : ayS) m += a; out.nums["ay_mean"] = m / ayS.size(); }
    return 0;
}

int Runner::RoadClass(const rapidjson::Value& r) {
    std::string c = jstr(r, "class", "B");
    return c == "A" ? 1 : c == "B" ? 2 : c == "C" ? 3 : c == "D" ? 4 : 2;
}

int Runner::Straight(const rapidjson::Value& spec, Summary& out, int kind) {
    // kind 0 straight (accel / brake / coast / hold), 1 kerb strike, 2 rough road
    double v0 = jnum(spec, "speed_kmh", kind == 0 ? 0 : 60) / 3.6, L = jnum(spec, "distance", kind == 2 ? 200 : 75);
    std::string mode = jstr(spec, "mode", kind == 0 ? "accel" : "hold");
    SetupTerrain(spec);
    double lead = kind == 0 ? 0 : jnum(spec, "lead_m", 15);
    if (kind == 1 && spec.HasMember("kerb")) {
        Kerb kb = parseKerb(spec["kerb"]); std::string side = jstr(spec, "side", "left");
        const auto& c = car.G.ax[0].c[0]; double halfTrack = c.contact.y();
        if (!spec["kerb"].HasMember("x0")) kb.x0 = lead + 5;
        if (!spec["kerb"].HasMember("n0")) {
            double w = jnum(spec["kerb"], "width", 0.5);
            if (side == "left") { kb.n0 = halfTrack - 0.5 * w + jnum(spec, "offset", 0); kb.n1 = kb.n0 + w; }
            else if (side == "right") { kb.n1 = -halfTrack + 0.5 * w - jnum(spec, "offset", 0); kb.n0 = kb.n1 - w; }
            else { kb.n0 = -halfTrack - 0.5 * w; kb.n1 = halfTrack + 0.5 * w; }
        }
        car.terrain->kerbs.push_back(kb);
    }
    if (kind == 2) {
        std::vector<double> zl = jarr(spec, "zl"), zr = jarr(spec, "zr");
        double halfTrack = car.G.ax[0].c[0].contact.y();
        if (!zl.empty() && zl.size() == zr.size()) {
            auto& T = *car.terrain; T.rmode = 1; T.zl = zl; T.zr = zr; for (auto& z : T.zl) z *= 1e-3; for (auto& z : T.zr) z *= 1e-3;
            T.rdx = jnum(spec, "dx", 0.02); T.rlen = T.rdx * (zl.size() - 1); T.rhalf = halfTrack;
        } else {
            const rapidjson::Value& r = spec.HasMember("road") ? spec["road"] : spec;
            car.terrain->makeIsoRoad(RoadClass(r), jnum(r, "gd", 0), L + lead + 20, (int)jnum(r, "seed", 1), halfTrack, false);
        }
    }
    int n = 400; std::vector<double> x(n), y(n, 0);
    double total = lead + L + 60;
    for (int i = 0; i < n; i++) x[i] = -lead + total * i / (n - 1);
    ed::Track tr; buildTrack(tr, x, y, false);
    double dt = Dt(spec); int every = Every(spec, dt);
    car.Build(-lead, 0, 0, v0, false);
    ed::Driver drv; std::vector<double> vr(n, std::max(v0, 1.0)), ar(n, 0);
    drv.m = &car.M; drv.path = &tr; drv.vRef = vr; drv.aRef = ar; drv.localScale.assign(n, 1.0); drv.wheelbase = car.frontAxleX - car.rearAxleX;
    ed::DriverState st{}; st.sGuess = 0; double xs[ED_STATE_N];
    double maxTime = jnum(spec, "max_time", 30); int nmax = (int)(maxTime / dt);
    int driverEvery = std::max(1, (int)std::lround(1e-3 / dt));
    double t75 = std::nan(""), vEnd = 0, maxAx = 0, minAx = 0, tStart = std::nan("");
    std::vector<double> fz[4]; std::vector<double> trav[4];
    std::map<std::string, double> peaks;
    bool timing = false;
    for (int k = 0; k < nmax; k++) {
        double X, Y, psi, u, v, r; car.ChassisState(X, Y, psi, u, v, r);
        if (k % driverEvery == 0) {
            car.DriverState(xs); ed_controls c = drv.Update(st, xs, dt * driverEvery);
            car.ctl.Rack = c.Rack; car.ctl.RackRate = c.RackRate;
            if (kind == 0 && mode == "accel") { car.ctl.Throttle = 1; car.ctl.Brake = 0; }
            else if (kind == 0 && mode == "brake") { car.ctl.Throttle = 0; car.ctl.Brake = 1; }
            else if (kind == 0 && mode == "coast") { car.ctl.Throttle = 0; car.ctl.Brake = 0; }
            else { car.ctl.Throttle = c.Throttle; car.ctl.Brake = c.Brake; }
        }
        car.Step(dt);
        car.ChassisState(X, Y, psi, u, v, r);
        if (!timing && X >= 0) { timing = true; tStart = car.Time(); }
        if (timing) {
            ChVector3d a = car.LocalAccel(); maxAx = std::max(maxAx, a.x() / ed::G); minAx = std::min(minAx, a.x() / ed::G);
            for (int i = 0; i < 4; i++) { fz[i].push_back(car.tyre[i]->Fz); trav[i].push_back(car.Travel(i) * 1000); }
            if (k % every == 0) Sample(X, Y);
            if (X >= L) { t75 = car.Time() - tStart; vEnd = u; break; }
            if (kind == 0 && mode == "brake" && u < 0.3) { t75 = car.Time() - tStart; vEnd = u; break; }
        }
        if (!Tick(std::max(0.0, X + lead) / (L + lead))) return 2;
    }
    out.nums["time"] = t75; out.nums["speed_end_kmh"] = vEnd * 3.6; out.nums["max_ax"] = maxAx; out.nums["min_ax"] = minAx;
    if (kind == 0 && mode == "brake") { double X, Y, psi, u, v, r; car.ChassisState(X, Y, psi, u, v, r); out.nums["stopping_distance"] = X; }
    for (int i = 0; i < 4; i++) {
        if (fz[i].empty()) continue;
        std::string c = CN[i]; double mx = 0, mn = 1e18, mean = 0, tmx = -1e18, tmn = 1e18; int lift = 0;
        for (size_t r = 0; r < fz[i].size(); r++) { mx = std::max(mx, fz[i][r]); mn = std::min(mn, fz[i][r]); mean += fz[i][r]; if (fz[i][r] < 1) lift++; tmx = std::max(tmx, trav[i][r]); tmn = std::min(tmn, trav[i][r]); }
        mean /= fz[i].size(); double var = 0; for (double f : fz[i]) var += (f - mean) * (f - mean); var /= fz[i].size();
        out.nums["Fz_max_" + c] = mx; out.nums["Fz_min_" + c] = mn; out.nums["Fz_mean_" + c] = mean;
        out.nums["dynamic_load_coefficient_" + c] = mean > 0 ? std::sqrt(var) / mean : std::nan("");  // RMS load variation / static
        out.nums["wheel_lift_time_" + c] = lift * dt; out.nums["travel_max_" + c] = tmx; out.nums["travel_min_" + c] = tmn;
        double rmsT = 0; double mT = 0; for (double t : trav[i]) mT += t; mT /= trav[i].size(); for (double t : trav[i]) rmsT += (t - mT) * (t - mT);
        out.nums["travel_rms_" + c] = std::sqrt(rmsT / trav[i].size());
    }
    // peak member loads and element velocities from the recorded channels
    for (size_t j = 0; j < rec.names.size(); j++) {
        const std::string& nm = rec.names[j];
        bool load = nm.rfind("load_", 0) == 0, vel = nm.find("_velocity") != std::string::npos && (nm.rfind("front_", 0) == 0 || nm.rfind("rear_", 0) == 0);
        if (!load && !vel) continue;
        double mx = 0; for (double v : rec.cols[j]) if (std::isfinite(v)) mx = std::max(mx, std::fabs(v));
        out.nums["peak_" + nm] = mx;
    }
    return 0;
}

int Runner::Lap(const rapidjson::Value& spec, Summary& out) {
    if (!spec.HasMember("track")) throw std::runtime_error("lap: missing track");
    const auto& t = spec["track"];
    std::vector<double> x = jarr(t, "x"), y = jarr(t, "y");
    bool closed = jbool(t, "closed", true);
    if (x.size() < 10 || x.size() != y.size()) throw std::runtime_error("lap: track needs x and y (same length, >= 10 points)");
    ed::Track tr; buildTrack(tr, x, y, closed);
    // when the caller gives the track's own S / Psi / K (the 15-DOF model's path), use them as they are
    auto S = jarr(t, "s"), P = jarr(t, "psi"), K = jarr(t, "k");
    if (S.size() == x.size() && P.size() == x.size() && K.size() == x.size()) { tr.S = S; tr.Psi = P; tr.K = K; tr.Length = jnum(t, "length", tr.Length); }
    std::vector<double> vr = jarr(spec, "vref"), ar = jarr(spec, "aref");
    if ((int)vr.size() != tr.N) throw std::runtime_error("lap: vref must have one value per track point");
    if ((int)ar.size() != tr.N) ar.assign(tr.N, 0);
    SetupTerrain(spec);
    double lead = jnum(spec, "lead_m", 25);
    double sStart = closed ? tr.Length - lead : 0;
    int idx = (int)(tr.Wrap(sStart) / tr.Length * tr.N) % tr.N;
    double v0 = closed ? vr[idx] : jnum(spec, "speed_start_kmh", vr[0] * 3.6) / 3.6;
    double maxTime = jnum(spec, "max_time", 400);
    return Follow(spec, out, tr, vr, ar, sStart, v0, maxTime, closed, tr.Length);
}

int Runner::Run(const std::string& specJson, Summary& out, std::string& err) {
    rapidjson::Document d; d.Parse(specJson.c_str());
    if (d.HasParseError() || !d.IsObject()) { err = "run spec JSON does not parse"; return 1; }
    std::string type = jstr(d, "type", "");
    car.gripScale = jnum(d, "grip", 1.0);
    rec = Recorder();
    try {
        int rc;
        if (type == "settle") rc = Settle(d, out);
        else if (type == "kc") rc = KandC(d, out);
        else if (type == "step_steer") rc = SteerTest(d, out, 0);
        else if (type == "sine_steer") rc = SteerTest(d, out, 1);
        else if (type == "freq_sweep") rc = SteerTest(d, out, 2);
        else if (type == "constant_radius") rc = ConstantRadius(d, out);
        else if (type == "straight") rc = Straight(d, out, 0);
        else if (type == "kerb") rc = Straight(d, out, 1);
        else if (type == "road") rc = Straight(d, out, 2);
        else if (type == "lap") rc = Lap(d, out);
        else { err = "unknown run type '" + type + "'"; return 1; }
        out.strs["type"] = type;
        out.nums["samples"] = (double)rec.rows();
        out.nums["sim_time"] = car.sys ? car.Time() : 0;
        return rc;
    } catch (const std::exception& e) {
        err = std::string("run failed: ") + e.what(); return 1;
    }
}

}  // namespace edc
