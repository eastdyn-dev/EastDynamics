// EastDynamics multibody engine - C interface (edchrono.h).
#define EDC_BUILD
#include "../include/edchrono.h"

#include <cstring>
#include <memory>
#include <string>

#include "edc_runs.hpp"
#include "edcore.h"
#include "chrono/ChVersion.h"


namespace {
struct Car {
    ed::Model model; edc::Geometry geom; std::unique_ptr<edc::EdCar> car;
};
void put(char* dst, int len, const std::string& s) {
    if (!dst || len <= 0) return;
    size_t n = std::min((size_t)len - 1, s.size()); std::memcpy(dst, s.data(), n); dst[n] = 0;
}
}  // namespace

extern "C" {

EDC_API int edc_abi_version(void) { return EDC_ABI_VERSION; }
EDC_API int edc_model_abi_version(void) { return ED_ABI_VERSION; }
EDC_API const char* edc_build_info(void) {
    static std::string s = std::string("EastDynamicsChrono ") + std::to_string(EDC_ABI_VERSION) + " (Project Chrono " + CHRONO_VERSION + ", model ABI " + std::to_string(ED_ABI_VERSION) + ")";
    return s.c_str();
}

EDC_API void* edc_car_create(const double* blob, int n, const char* geometry_json, char* err, int errlen) {
    try {
        auto c = std::make_unique<Car>();
        std::string e;
        if (!ed::parseModel(c->model, blob, n, e)) { put(err, errlen, "model: " + e); return nullptr; }
        if (!edc::parseGeometry(geometry_json ? geometry_json : "", c->geom, e)) { put(err, errlen, "geometry: " + e); return nullptr; }
        c->car = std::make_unique<edc::EdCar>(c->model, c->geom);
        // build once to check that the model assembles
        c->car->terrain = chrono_types::make_shared<edc::EdTerrain>();
        c->car->Build(0, 0, 0, 0, false);
        return c.release();
    } catch (const std::exception& ex) {
        put(err, errlen, std::string("car: ") + ex.what()); return nullptr;
    }
}

EDC_API void edc_car_free(void* car) { delete static_cast<Car*>(car); }

EDC_API int edc_car_describe(void* car, char* out, int len) {
    auto c = static_cast<Car*>(car); if (!c || !c->car) return 0;
    std::string s; c->car->Describe(s); put(out, len, s); return (int)s.size() + 1;
}

EDC_API int edc_run_live(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed, char* err, int errlen,
                         edc_progress_fn progress, edc_sample_fn sample, void* user) {
    auto c = static_cast<Car*>(car);
    if (!c || !c->car) { put(err, errlen, "no car"); return 1; }
    edc::Runner run(*c->car); run.progress = progress; run.sample = sample; run.user = user;
    edc::Summary sum; std::string e;
    int rc = run.Run(spec_json ? spec_json : "{}", sum, e);
    if (rc == 1) { put(err, errlen, e); return 1; }
    if (csv_path && *csv_path) {
        if (!run.rec.writeCsv(csv_path, e)) { put(err, errlen, e); return 1; }
    }
    std::string s = sum.str();
    if (summary_needed) *summary_needed = (int)s.size() + 1;
    put(summary, len, s);
    return rc;
}

EDC_API int edc_run(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed, char* err, int errlen,
                    edc_progress_fn progress, void* user) {
    return edc_run_live(car, spec_json, csv_path, summary, len, summary_needed, err, errlen, progress, nullptr, user);
}

}  // extern "C"
