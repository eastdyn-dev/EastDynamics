// EastDynamics native core - transcendental functions from the bundled openlibm (FreeBSD msun), so the C++ core gives the
// same results and speed on Windows and Linux, independent of the C runtime it is linked against.
#pragma once
#ifdef ED_SYSTEM_MATH
#include <cmath>
namespace ed {
inline double Sin(double x) { return std::sin(x); } inline double Cos(double x) { return std::cos(x); } inline double Tan(double x) { return std::tan(x); }
inline double Atan(double x) { return std::atan(x); } inline double Atan2(double y, double x) { return std::atan2(y, x); } inline double Asin(double x) { return std::asin(x); }
inline double Acos(double x) { return std::acos(x); } inline double Exp(double x) { return std::exp(x); } inline double Pow(double x, double y) { return std::pow(x, y); }
inline double Log(double x) { return std::log(x); } inline double Log10(double x) { return std::log10(x); } inline double Fmod(double x, double y) { return std::fmod(x, y); }
}
#else
extern "C" {
double olm_sin(double); double olm_cos(double); double olm_tan(double); double olm_atan(double); double olm_atan2(double, double);
double olm_asin(double); double olm_acos(double); double olm_exp(double); double olm_pow(double, double); double olm_log(double); double olm_log10(double); double olm_fmod(double, double);
}
namespace ed {
inline double Sin(double x) { return olm_sin(x); }
inline double Cos(double x) { return olm_cos(x); }
inline double Tan(double x) { return olm_tan(x); }
inline double Atan(double x) { return olm_atan(x); }
inline double Atan2(double y, double x) { return olm_atan2(y, x); }
inline double Asin(double x) { return olm_asin(x); }
inline double Acos(double x) { return olm_acos(x); }
inline double Exp(double x) { return olm_exp(x); }
inline double Pow(double x, double y) { return olm_pow(x, y); }
inline double Log(double x) { return olm_log(x); }
inline double Log10(double x) { return olm_log10(x); }
inline double Fmod(double x, double y) { return olm_fmod(x, y); }
}
#endif
