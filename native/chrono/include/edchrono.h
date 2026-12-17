/* EastDynamics multibody engine (Project Chrono) - C interface.
 *
 * EastDynamicsChrono.dll builds a full multibody model of the car in Project Chrono (Chrono::Vehicle): wishbones,
 * uprights, toe links, push / pull rods and rockers as rigid bodies and joints at the hardpoints, the heave / roll or
 * coil-over elements between the rockers, an optional compliant rack and compliant mounts (bushings), and four
 * tyres in contact with a 3-D road (flat, kerbs, ISO 8608 roughness, pads of a K&C rig or a height grid).
 *
 * The force laws are the ones of the 15-DOF model: the car is created from the same packed model blob the C++ core
 * (EastDynamicsCore, ED_ABI_VERSION) reads, so the tyres (PAC2002, combined slip, grip scale), spring curves and
 * preloads, dampers, bump / droop stops, anti-roll bar, aero map, powertrain, brakes, TC / ABS and the path-following
 * driver are bit-for-bit the same code. Only the mechanics differ: the multibody car has no kinematic tables, no
 * virtual-work jacking forces and no assumed roll / pitch centres - those come out of the geometry.
 *
 * Geometry, masses and compliance that the 15-DOF model does not need are passed as JSON (see README.md).
 * Runs (static settle, K&C rig, step / sine / frequency steer, constant radius, straight line, kerb strikes,
 * rough road, a lap driven by the path-following driver) are described by a JSON spec; every run writes its
 * channels to a CSV file (header "name [unit]") and returns a JSON summary.
 *
 * Objects are not thread safe: use one car per thread.
 */
#ifndef EDCHRONO_H
#define EDCHRONO_H

#ifdef _WIN32
#  ifdef EDC_BUILD
#    define EDC_API __declspec(dllexport)
#  else
#    define EDC_API __declspec(dllimport)
#  endif
#else
#  define EDC_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Interface version of this library (EDC_ABI_VERSION) and the packed-model version it reads (ED_ABI_VERSION). */
#define EDC_ABI_VERSION 2
EDC_API int edc_abi_version(void);
EDC_API int edc_model_abi_version(void);
EDC_API const char* edc_build_info(void);

/* Progress callback: fraction 0..1; return non-zero to cancel the run. */
typedef int (*edc_progress_fn)(double fraction, void* user);

/* Creates a car from the packed 15-DOF model (blob, n doubles) and the multibody geometry (JSON, UTF-8).
 * Returns NULL on failure with a message in err. */
EDC_API void* edc_car_create(const double* blob, int n, const char* geometry_json, char* err, int errlen);
EDC_API void edc_car_free(void* car);

/* Describes the multibody model (bodies, joints, force elements, masses) as JSON. Returns the length written
 * (or needed, when larger than len). */
EDC_API int edc_car_describe(void* car, char* out, int len);

/* Runs one manoeuvre. spec_json: {"type": "settle" | "kc" | "step_steer" | "sine_steer" | "freq_sweep" |
 * "constant_radius" | "straight" | "kerb" | "road" | "lap", ...}. Channels are written to csv_path (may be NULL);
 * the summary (JSON object of numbers and arrays) to summary (len bytes). Returns 0 on success, 1 on error
 * (message in err), 2 when cancelled. The summary length needed is returned through summary_needed when the
 * buffer is too small (the summary is then truncated). */
EDC_API int edc_run(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed,
                    char* err, int errlen, edc_progress_fn progress, void* user);

/* Live sample callback (ABI 2): called with every recorded row while the run computes: n values in the order of
 * names (the channel names, '\n'-separated; the same pointer and order for the whole run). Return non-zero to cancel.
 * The callback may block (e.g. to pace the run to real time). */
typedef int (*edc_sample_fn)(const double* row, int n, const char* names, void* user);

/* edc_run with a live sample callback (may be NULL). */
EDC_API int edc_run_live(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed,
                         char* err, int errlen, edc_progress_fn progress, edc_sample_fn sample, void* user);

#ifdef __cplusplus
}
#endif
#endif
