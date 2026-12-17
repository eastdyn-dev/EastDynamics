/* EastDynamics native simulation core (C++), C interface for the C# application.
 *
 * The C# side builds a vehicle model (kinematic tables, rockers, tyres, aero map, powertrain ...) and packs it into a
 * flat array of doubles (see src/Native/NativeCore.cs, NativePack). The native core then runs every time-domain
 * inner loop: the 15-DOF derivative, the RK4 step with road input, the model outputs, the path-following driver and
 * the NMPC cost roll-outs. All objects are immutable after creation (except the wind and the driver's speed scales,
 * which the caller sets between runs), so one model can be shared by any number of threads.
 */
#ifndef EDCORE_H
#define EDCORE_H

#ifdef _WIN32
#define ED_API __declspec(dllexport)
#else
#define ED_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Driver inputs; same layout as the C# struct EastLap.Dynamics.Controls. */
typedef struct ed_controls { double Rack, Throttle, Brake, RackRate, SteerTorque, SteerByTorque; } ed_controls;

#define ED_ABI_VERSION 5
#define ED_STATE_N 40   /* S.N in VehicleModel.cs */
#define ED_OUT_N 129    /* doubles in one packed ModelOut (see NativeCore.UnpackOut) */
#define ED_ENV_N 11     /* RoadEnv.Pack: active, grade, bank, heading, mu[4], windSet, windX, windY */
#define ED_DRV_STATE_N 7
#define ED_NMPC_PARAMS_N 20

ED_API int ed_abi_version(void);
ED_API const char* ed_build_info(void);

/* Vehicle model from the packed blob. Returns NULL on error (message in err). */
ED_API void* ed_model_create(const double* blob, int n, char* err, int errlen);
ED_API void ed_model_free(void* model);
ED_API void ed_model_set_wind(void* model, double windX, double windY);

/* x: ED_STATE_N states; dx: ED_STATE_N derivatives; out: ED_OUT_N doubles or NULL; road4: 4 road heights (m) or NULL. */
ED_API void ed_derivative(const void* model, const double* x, const ed_controls* c, double* dx, double* out, const double* road4);

/* Road profile (ISO 8608 heights, left / right tracks) for the RK4 step. */
ED_API void* ed_road_create(const double* zl, const double* zr, int n, double dx, double len);
ED_API void ed_road_free(void* road);

/* One RK4 step of dt (s); distance (m) is advanced as in Simulator.Step. road may be NULL. */
ED_API void ed_step(const void* model, const void* road, double dt, double* x, const ed_controls* c, double* distance);
/* n RK4 steps with fixed controls (no outputs). */
ED_API void ed_steps(const void* model, const void* road, double dt, int n, double* x, const ed_controls* c, double* distance);
/* Model outputs at the current state (road at distance). */
ED_API void ed_outputs(const void* model, const void* road, double distance, const double* x, const ed_controls* c, double* out);

/* With the road environment env (ED_ENV_N doubles or NULL: flat, mu 1, the model's wind) and the integration method
 * (0 RK4, 1 RK2 Heun, 2 Euler, 3 Adams-Bashforth 2, 4 Adams-Bashforth-Moulton 2); hist (ED_STATE_N + 1 doubles: a flag and the
 * previous derivative) carries the multistep methods' history between calls, or NULL. */
ED_API void ed_derivative_env(const void* model, const double* x, const ed_controls* c, double* dx, double* out, const double* road4, const double* env);
ED_API void ed_step_env(const void* model, const void* road, const double* env, int method, double* hist, double dt, double* x, const ed_controls* c, double* distance);
ED_API void ed_steps_env(const void* model, const void* road, const double* env, int method, double* hist, double dt, int n, double* x, const ed_controls* c, double* distance);
ED_API void ed_outputs_env(const void* model, const void* road, const double* env, double distance, const double* x, const ed_controls* c, double* out);

/* Track centreline (resampled arrays of Track.cs). */
ED_API void* ed_track_create(const double* S, const double* X, const double* Y, const double* Psi, const double* K, int n, double length, int closed);
ED_API void ed_track_free(void* track);
ED_API void ed_track_project(const void* track, double x, double y, double sGuess, double window, double* s, double* n);

/* Path- and speed-following driver (PathDriver). settings: preview time, lateral, heading, speed and yaw-rate gains. */
ED_API void* ed_driver_create(const void* model, const void* track, const double* vRef, const double* aRef, int n, const double* settings5);
ED_API void ed_driver_free(void* driver);
ED_API void ed_driver_set_scale(void* driver, const double* localScale, int n, double speedScale);
/* state: sGuess, yawInt, rackPrev, speedInt, CurS, CurN, HeadingErr (updated in place). */
ED_API void ed_driver_update(const void* driver, double* state, const double* x, double dt, ed_controls* c);
ED_API double ed_driver_vref(const void* driver, double s);

/* NMPC predicted cost (NmpcController.Cost) of move-blocked corrections zz (2 * blocks) from state x0 with the driver in drvState.
 * params (ED_NMPC_PARAMS_N): horizon, predDt, blockLen, blocks, tol, WTrack, WBand, WSlip, WSmooth, WOver, WUnder, WTerm,
 * OverMargin, UnderMargin, SlipLimit, SteerCorr, 0, 0, 0, 0. bandLo / bandHi may be NULL (then +/- tol). */
ED_API double ed_nmpc_cost(const void* driver, const double* params, const double* bandLo, const double* bandHi, int nBand,
                           const double* x0, const double* drvState, const double* zz, int nz);

#ifdef __cplusplus
}
#endif
#endif
