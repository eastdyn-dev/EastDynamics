# EastDynamics native simulation core. The release DLL is built with native/build.sh (MinGW-w64); this file lets the
# core be built with CMake as well (MSVC or MinGW). With MSVC the bundled openlibm is not used (ED_SYSTEM_MATH): the
# results then differ from the reference build only by the C runtime's rounding.
cmake_minimum_required(VERSION 3.16)
project(EastDynamicsCore CXX C)
set(CMAKE_CXX_STANDARD 17)
set(SRC src/api.cpp src/model.cpp src/tyre.cpp src/expr.cpp src/drive.cpp)
add_library(EastDynamicsCore SHARED ${SRC})
target_include_directories(EastDynamicsCore PRIVATE include)
if(MSVC)
  target_compile_definitions(EastDynamicsCore PRIVATE ED_SYSTEM_MATH)
  target_compile_options(EastDynamicsCore PRIVATE /O2 /fp:precise)
else()
  set(OLM e_acos s_sin s_cos k_sin k_cos e_rem_pio2 k_rem_pio2 s_tan k_tan s_atan e_atan2 e_asin e_exp e_pow e_log e_log10 e_fmod)
  set(OLM_SRC "")
  foreach(f ${OLM})
    list(APPEND OLM_SRC third_party/openlibm/src/${f}.c)
  endforeach()
  add_library(edolm OBJECT ${OLM_SRC})
  target_include_directories(edolm PRIVATE third_party/openlibm third_party/openlibm/include third_party/openlibm/amd64 third_party/openlibm/src)
  target_compile_definitions(edolm PRIVATE __BSD_VISIBLE sin=olm_sin cos=olm_cos tan=olm_tan atan=olm_atan atan2=olm_atan2 asin=olm_asin acos=olm_acos
    exp=olm_exp pow=olm_pow log=olm_log log10=olm_log10 fmod=olm_fmod __kernel_sin=olm_kernel_sin __kernel_cos=olm_kernel_cos __kernel_tan=olm_kernel_tan
    __ieee754_rem_pio2=olm_rem_pio2 __kernel_rem_pio2=olm_kernel_rem_pio2)
  set_target_properties(edolm PROPERTIES POSITION_INDEPENDENT_CODE ON C_STANDARD 99)
  target_compile_options(edolm PRIVATE -O3 -fno-fast-math -ffp-contract=off -fno-strict-aliasing -w)
  target_sources(EastDynamicsCore PRIVATE $<TARGET_OBJECTS:edolm>)
  target_compile_options(EastDynamicsCore PRIVATE -O3 -fno-fast-math -ffp-contract=off -fno-math-errno -fvisibility=hidden)
endif()

# The FMI 2.0 co-simulation binary (File > Export > FMU packs it): the core and fmu/fmu2.cpp in one library named exactly
# EastDynamicsVehicle(.dll/.so), as the FMU's model identifier requires.
add_library(EastDynamicsVehicle SHARED ${SRC} fmu/fmu2.cpp)
target_include_directories(EastDynamicsVehicle PRIVATE include)
set_target_properties(EastDynamicsVehicle PROPERTIES PREFIX "")
if(MSVC)
  target_compile_definitions(EastDynamicsVehicle PRIVATE ED_SYSTEM_MATH)
  target_compile_options(EastDynamicsVehicle PRIVATE /O2 /fp:precise)
else()
  target_sources(EastDynamicsVehicle PRIVATE $<TARGET_OBJECTS:edolm>)
  target_compile_options(EastDynamicsVehicle PRIVATE -O3 -fno-fast-math -ffp-contract=off -fno-math-errno -fvisibility=hidden)
endif()
