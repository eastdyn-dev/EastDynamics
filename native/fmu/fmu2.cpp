// EastDynamics vehicle as an FMI 2.0 co-simulation FMU: the 15-DOF model of the native core, with the vehicle data packed by
// EastDynamics into resources/vehicle.edfmu (File > Export > FMU). The FMU integrates internally with a fixed step (the step
// size parameter, 1 ms by default) and the integration method chosen in Run setup.
//
// The FMI 2.0 types and function signatures below follow the FMI 2.0 standard (fmi2TypesPlatform.h, fmi2FunctionTypes.h).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include "../include/edcore.h"

#if defined(_WIN32)
#define FMI2_EXPORT extern "C" __declspec(dllexport)
#else
#define FMI2_EXPORT extern "C" __attribute__((visibility("default")))
#endif

typedef void* fmi2Component; typedef void* fmi2ComponentEnvironment; typedef void* fmi2FMUstate; typedef unsigned int fmi2ValueReference;
typedef double fmi2Real; typedef int fmi2Integer; typedef int fmi2Boolean; typedef char fmi2Char; typedef const fmi2Char* fmi2String; typedef char fmi2Byte;
#define fmi2True 1
#define fmi2False 0
typedef enum { fmi2OK, fmi2Warning, fmi2Discard, fmi2Error, fmi2Fatal, fmi2Pending } fmi2Status;
typedef enum { fmi2ModelExchange, fmi2CoSimulation } fmi2Type;
typedef enum { fmi2DoStepStatus, fmi2PendingStatus, fmi2LastSuccessfulTime, fmi2Terminated } fmi2StatusKind;
typedef void (*fmi2CallbackLogger)(fmi2ComponentEnvironment, fmi2String, fmi2Status, fmi2String, fmi2String, ...);
typedef void* (*fmi2CallbackAllocateMemory)(size_t, size_t);
typedef void (*fmi2CallbackFreeMemory)(void*);
typedef void (*fmi2StepFinished)(fmi2ComponentEnvironment, fmi2Status);
typedef struct { const fmi2CallbackLogger logger; const fmi2CallbackAllocateMemory allocateMemory; const fmi2CallbackFreeMemory freeMemory; const fmi2StepFinished stepFinished; const fmi2ComponentEnvironment componentEnvironment; } fmi2CallbackFunctions;

namespace {
const double kDeg = 180.0 / 3.14159265358979323846;
enum { S_X = 0, S_Y = 1, S_PSI = 2, S_U = 3, S_V = 4, S_R = 5, S_Z = 6, S_PHI = 8, S_THETA = 10, S_OM = 20, S_RACK = 29, S_SW = 38, S_SWD = 39 };
// value references
enum { VR_SW = 0, VR_THR = 1, VR_BRK = 2, VR_TQ = 3, VR_BYTQ = 4, VR_V0 = 10, VR_DT = 11, VR_OUT0 = 100, N_OUT = 30 };

struct Fmu {
    std::string name; const fmi2CallbackFunctions* cb = nullptr; bool log = false;
    void* model = nullptr; int method = 0; double dt = 0.001, rackPerDeg = 0.24, v0 = 10, rw[4] = {0.2, 0.2, 0.2, 0.2};
    std::vector<double> x0, x, hist; double t = 0, dist = 0; ed_controls c{}; double sw = 0, tq = 0, byTq = 0; bool freed = false; double out[ED_OUT_N];
    void msg(fmi2Status st, const char* cat, const std::string& m) const { if (cb && cb->logger && (log || st >= fmi2Warning)) cb->logger(cb->componentEnvironment, name.c_str(), st, cat, "%s", m.c_str()); }
};

std::string FromUri(const char* u) {
    std::string s = u ? u : "";
    if (s.compare(0, 8, "file:///") == 0) {
#if defined(_WIN32)
        s = s.substr(8);
#else
        s = s.substr(7);
#endif
    } else if (s.compare(0, 7, "file://") == 0) s = s.substr(7);
    else if (s.compare(0, 5, "file:") == 0) s = s.substr(5);
    std::string o; for (size_t i = 0; i < s.size(); i++) { if (s[i] == '%' && i + 2 < s.size()) { o += (char)strtol(s.substr(i + 1, 2).c_str(), nullptr, 16); i += 2; } else o += s[i]; }
    while (!o.empty() && (o.back() == '/' || o.back() == '\\')) o.pop_back();
    return o;
}

bool Load(Fmu* f, const std::string& dir) {
    std::string path = dir + "/vehicle.edfmu"; FILE* fp = fopen(path.c_str(), "rb");
    if (!fp) { f->msg(fmi2Error, "logStatusError", "cannot open " + path); return false; }
    std::vector<double> d; double v; while (fread(&v, sizeof(double), 1, fp) == 1) d.push_back(v); fclose(fp);
    // [magic 4.2, abi, method, dt, rackPerDeg, v0, rw x4, nx, x0..., nb, blob...]
    if (d.size() < 12 || d[0] != 4.2) { f->msg(fmi2Error, "logStatusError", "vehicle.edfmu is not an EastDynamics vehicle file"); return false; }
    if ((int)d[1] != ed_abi_version()) { f->msg(fmi2Error, "logStatusError", "vehicle.edfmu was written for another model version"); return false; }
    f->method = (int)d[2]; f->dt = d[3]; f->rackPerDeg = d[4]; f->v0 = d[5]; for (int i = 0; i < 4; i++) f->rw[i] = d[6 + i];
    size_t k = 10; int nx = (int)d[k++]; if (nx != ED_STATE_N || k + nx >= d.size()) { f->msg(fmi2Error, "logStatusError", "bad state size"); return false; }
    f->x0.assign(d.begin() + k, d.begin() + k + nx); k += nx; int nb = (int)d[k++]; if (k + nb > d.size()) { f->msg(fmi2Error, "logStatusError", "truncated vehicle data"); return false; }
    char err[256] = {0}; f->model = ed_model_create(d.data() + k, nb, err, sizeof err);
    if (!f->model) { f->msg(fmi2Error, "logStatusError", std::string("model: ") + err); return false; }
    return true;
}

void Reset(Fmu* f) {
    f->x = f->x0; f->hist.assign(ED_STATE_N + 1, 0.0); f->t = 0; f->dist = 0; f->freed = false;
    // the initial speed: forward speed and wheel spins
    double u0 = f->x0[S_U]; if (std::fabs(f->v0 - u0) > 1e-12) { f->x[S_U] = f->v0; for (int i = 0; i < 4; i++) f->x[S_OM + i] = f->v0 / f->rw[i]; }
}

void Controls(Fmu* f) {
    double sg = f->rackPerDeg >= 0 ? 1 : -1;
    f->c.Throttle = f->c.Throttle < 0 ? 0 : f->c.Throttle > 1 ? 1 : f->c.Throttle; f->c.Brake = f->c.Brake < 0 ? 0 : f->c.Brake > 1 ? 1 : f->c.Brake;
    if (f->byTq > 0.5) {
        if (!f->freed) { f->x[S_SW] = f->x[S_RACK]; f->x[S_SWD] = 0; f->freed = true; }
        f->c.SteerByTorque = 1; f->c.SteerTorque = sg * f->tq;
    } else { f->c.SteerByTorque = 0; f->freed = false; f->c.Rack = f->sw * f->rackPerDeg; f->c.RackRate = 0; }
}

double Output(Fmu* f, int i) {
    const std::vector<double>& x = f->x; const double* b = f->out;
    switch (i) {
        case 0: return x[S_X]; case 1: return x[S_Y]; case 2: return x[S_PSI] * kDeg; case 3: return x[S_U]; case 4: return x[S_V]; case 5: return x[S_R] * kDeg;
        case 6: return x[S_PHI] * kDeg; case 7: return x[S_THETA] * kDeg; case 8: return x[S_Z] * 1000; case 9: return b[0] / 9.80665; case 10: return b[1] / 9.80665; case 11: return b[2] * kDeg;
        case 12: return x[S_RACK];
        case 13: case 14: case 15: case 16: return b[16 + i - 13];
        case 17: case 18: case 19: case 20: return b[32 + i - 17] * kDeg;
        case 21: case 22: case 23: case 24: return x[S_OM + i - 21] * f->rw[i - 21] * 3.6;
        case 25: return 0.5 * (b[44] + b[45]) * kDeg;
        case 26: return f->dist;
        case 27: return (f->freed ? x[S_SW] : f->c.Rack) / f->rackPerDeg;
        case 28: return b[6];
        case 29: return b[102];
    }
    return 0;
}
void Refresh(Fmu* f) { ed_outputs_env(f->model, nullptr, nullptr, f->dist, f->x.data(), &f->c, f->out); }
} // namespace

FMI2_EXPORT const char* fmi2GetTypesPlatform(void) { return "default"; }
FMI2_EXPORT const char* fmi2GetVersion(void) { return "2.0"; }
FMI2_EXPORT fmi2Status fmi2SetDebugLogging(fmi2Component c, fmi2Boolean on, size_t, const fmi2String[]) { static_cast<Fmu*>(c)->log = on != 0; return fmi2OK; }

FMI2_EXPORT fmi2Component fmi2Instantiate(fmi2String instanceName, fmi2Type type, fmi2String, fmi2String resources, const fmi2CallbackFunctions* functions, fmi2Boolean, fmi2Boolean loggingOn) {
    Fmu* f = new Fmu(); f->name = instanceName ? instanceName : "vehicle"; f->cb = functions; f->log = loggingOn != 0;
    if (type != fmi2CoSimulation) { f->msg(fmi2Error, "logStatusError", "this FMU supports co-simulation only"); delete f; return nullptr; }
    if (!Load(f, FromUri(resources))) { delete f; return nullptr; }
    Reset(f); Controls(f); Refresh(f); return f;
}
FMI2_EXPORT void fmi2FreeInstance(fmi2Component c) { Fmu* f = static_cast<Fmu*>(c); if (!f) return; if (f->model) ed_model_free(f->model); delete f; }
FMI2_EXPORT fmi2Status fmi2SetupExperiment(fmi2Component c, fmi2Boolean, fmi2Real, fmi2Real startTime, fmi2Boolean, fmi2Real) { static_cast<Fmu*>(c)->t = startTime; return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2EnterInitializationMode(fmi2Component) { return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2ExitInitializationMode(fmi2Component c) { Fmu* f = static_cast<Fmu*>(c); double t = f->t; Reset(f); f->t = t; Controls(f); Refresh(f); return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2Terminate(fmi2Component) { return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2Reset(fmi2Component c) { Fmu* f = static_cast<Fmu*>(c); Reset(f); f->sw = f->tq = f->byTq = 0; f->c = ed_controls{}; Controls(f); Refresh(f); return fmi2OK; }

FMI2_EXPORT fmi2Status fmi2GetReal(fmi2Component c, const fmi2ValueReference vr[], size_t nvr, fmi2Real value[]) {
    Fmu* f = static_cast<Fmu*>(c);
    for (size_t k = 0; k < nvr; k++) {
        unsigned r = vr[k];
        if (r == VR_SW) value[k] = f->sw; else if (r == VR_THR) value[k] = f->c.Throttle; else if (r == VR_BRK) value[k] = f->c.Brake; else if (r == VR_TQ) value[k] = f->tq; else if (r == VR_BYTQ) value[k] = f->byTq;
        else if (r == VR_V0) value[k] = f->v0; else if (r == VR_DT) value[k] = f->dt;
        else if (r >= VR_OUT0 && r < VR_OUT0 + N_OUT) value[k] = Output(f, (int)(r - VR_OUT0));
        else { f->msg(fmi2Error, "logStatusError", "unknown value reference"); return fmi2Error; }
    }
    return fmi2OK;
}
FMI2_EXPORT fmi2Status fmi2SetReal(fmi2Component c, const fmi2ValueReference vr[], size_t nvr, const fmi2Real value[]) {
    Fmu* f = static_cast<Fmu*>(c);
    for (size_t k = 0; k < nvr; k++) {
        unsigned r = vr[k]; double v = value[k];
        if (r == VR_SW) f->sw = v; else if (r == VR_THR) f->c.Throttle = v; else if (r == VR_BRK) f->c.Brake = v; else if (r == VR_TQ) f->tq = v; else if (r == VR_BYTQ) f->byTq = v;
        else if (r == VR_V0) { f->v0 = v; Reset(f); }
        else if (r == VR_DT) { if (v <= 0 || v > 0.01) { f->msg(fmi2Error, "logStatusError", "step size must be in (0, 0.01] s"); return fmi2Error; } f->dt = v; }
        else { f->msg(fmi2Error, "logStatusError", "value reference is not settable"); return fmi2Error; }
    }
    Controls(f); Refresh(f); return fmi2OK;
}
FMI2_EXPORT fmi2Status fmi2DoStep(fmi2Component c, fmi2Real t, fmi2Real h, fmi2Boolean) {
    Fmu* f = static_cast<Fmu*>(c); if (h < 0) return fmi2Error;
    Controls(f); int n = (int)std::floor(h / f->dt + 1e-9); double rest = h - n * f->dt;
    for (int i = 0; i < n; i++) ed_step_env(f->model, nullptr, nullptr, f->method, f->hist.data(), f->dt, f->x.data(), &f->c, &f->dist);
    if (rest > 1e-12) ed_step_env(f->model, nullptr, nullptr, 0, f->hist.data(), rest, f->x.data(), &f->c, &f->dist);   // the remainder with RK4
    f->t = t + h; for (double v : f->x) if (!std::isfinite(v)) { f->msg(fmi2Error, "logStatusError", "the model diverged"); return fmi2Error; }
    Refresh(f); return fmi2OK;
}
FMI2_EXPORT fmi2Status fmi2CancelStep(fmi2Component) { return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2GetStatus(fmi2Component, const fmi2StatusKind, fmi2Status* v) { *v = fmi2OK; return fmi2OK; }
FMI2_EXPORT fmi2Status fmi2GetRealStatus(fmi2Component c, const fmi2StatusKind s, fmi2Real* v) { if (s == fmi2LastSuccessfulTime) { *v = static_cast<Fmu*>(c)->t; return fmi2OK; } return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetIntegerStatus(fmi2Component, const fmi2StatusKind, fmi2Integer*) { return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetBooleanStatus(fmi2Component, const fmi2StatusKind, fmi2Boolean* v) { *v = fmi2False; return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetStringStatus(fmi2Component, const fmi2StatusKind, fmi2String*) { return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetInteger(fmi2Component, const fmi2ValueReference[], size_t n, fmi2Integer[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetInteger(fmi2Component, const fmi2ValueReference[], size_t n, const fmi2Integer[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetBoolean(fmi2Component, const fmi2ValueReference[], size_t n, fmi2Boolean[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetBoolean(fmi2Component, const fmi2ValueReference[], size_t n, const fmi2Boolean[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetString(fmi2Component, const fmi2ValueReference[], size_t n, fmi2String[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetString(fmi2Component, const fmi2ValueReference[], size_t n, const fmi2String[]) { return n == 0 ? fmi2OK : fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetFMUstate(fmi2Component, fmi2FMUstate*) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetFMUstate(fmi2Component, fmi2FMUstate) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2FreeFMUstate(fmi2Component, fmi2FMUstate*) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SerializedFMUstateSize(fmi2Component, fmi2FMUstate, size_t*) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SerializeFMUstate(fmi2Component, fmi2FMUstate, fmi2Byte[], size_t) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2DeSerializeFMUstate(fmi2Component, const fmi2Byte[], size_t, fmi2FMUstate*) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetDirectionalDerivative(fmi2Component, const fmi2ValueReference[], size_t, const fmi2ValueReference[], size_t, const fmi2Real[], fmi2Real[]) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetRealInputDerivatives(fmi2Component, const fmi2ValueReference[], size_t, const fmi2Integer[], const fmi2Real[]) { return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetRealOutputDerivatives(fmi2Component, const fmi2ValueReference[], size_t, const fmi2Integer[], fmi2Real[]) { return fmi2Error; }
