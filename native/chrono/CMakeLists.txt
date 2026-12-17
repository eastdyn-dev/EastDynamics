# EastDynamicsChrono - the multibody engine (Project Chrono + the EastDynamics C++ core).
#
#   cmake -S native/chrono -B build-chrono -DCHRONO_SOURCE_DIR=<chrono> -DCHRONO_BUILD_DIR=<chrono build>  (Chrono built with
#         CH_ENABLE_MODULE_VEHICLE=ON, BUILD_SHARED_LIBS=OFF so the DLL carries Chrono with it)
#   cmake --build build-chrono --config Release
#
# Produces EastDynamicsChrono.dll / libEastDynamicsChrono.so (C interface: include/edchrono.h) and edc_test, a
# command-line runner (edc_test <model.blob> <geometry.json> <spec.json> [out.csv]).
# For the Windows DLL use native/chrono/build_mingw.sh, which fetches, pins and builds Chrono with MinGW-w64 first.
cmake_minimum_required(VERSION 3.18)
project(EastDynamicsChrono CXX C)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Chrono: either an installed / built package (Chrono_DIR) or, as the build scripts do, only the two libraries we
# need from a Chrono source tree and its build tree (CHRONO_SOURCE_DIR, CHRONO_BUILD_DIR): building ChronoModels_* is
# not needed.
set(CHRONO_SOURCE_DIR "" CACHE PATH "Project Chrono source tree")
set(CHRONO_BUILD_DIR "" CACHE PATH "Project Chrono build tree (Chrono_core and Chrono_vehicle built, static)")
if(CHRONO_SOURCE_DIR AND CHRONO_BUILD_DIR)
  set(EIGEN3_INCLUDE_DIR "" CACHE PATH "Eigen headers (when no Eigen3 CMake package is installed)")
  if(NOT EIGEN3_INCLUDE_DIR)
    find_package(Eigen3 REQUIRED NO_MODULE)
    set(EDC_EIGEN Eigen3::Eigen)
  endif()
  find_package(Threads REQUIRED)
  find_library(CH_CORE_LIB NAMES Chrono_core PATHS ${CHRONO_BUILD_DIR}/lib ${CHRONO_BUILD_DIR}/lib/Release NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH REQUIRED)
  find_library(CH_VEHICLE_LIB NAMES Chrono_vehicle PATHS ${CHRONO_BUILD_DIR}/lib ${CHRONO_BUILD_DIR}/lib/Release NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH REQUIRED)
  add_library(edc_chrono INTERFACE)
  target_include_directories(edc_chrono INTERFACE ${CHRONO_SOURCE_DIR}/src ${CHRONO_BUILD_DIR} ${CHRONO_SOURCE_DIR}/src/chrono/collision/bullet
    ${CHRONO_SOURCE_DIR}/src/chrono_thirdparty ${CHRONO_SOURCE_DIR}/src/chrono_thirdparty/HACDv2)
  target_compile_definitions(edc_chrono INTERFACE CH_STATIC CH_IGNORE_DEPRECATED)
  # Chrono 11 builds its bundled yaml-cpp by default (CH_ENABLE_YAML), and its public headers then include it
  find_library(CH_YAML_LIB NAMES yaml-cpp PATHS ${CHRONO_BUILD_DIR}/lib ${CHRONO_BUILD_DIR}/lib/Release NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
  if(CH_YAML_LIB)
    target_include_directories(edc_chrono INTERFACE ${CHRONO_SOURCE_DIR}/src/chrono_thirdparty/yaml-cpp/include)
    target_compile_definitions(edc_chrono INTERFACE YAML_CPP_STATIC_DEFINE)
  else()
    set(CH_YAML_LIB "")
  endif()
  target_link_libraries(edc_chrono INTERFACE ${CH_VEHICLE_LIB} ${CH_CORE_LIB} ${CH_YAML_LIB} ${EDC_EIGEN} Threads::Threads)
  if(EIGEN3_INCLUDE_DIR)
    target_include_directories(edc_chrono INTERFACE ${EIGEN3_INCLUDE_DIR})
  endif()
  if(MSVC)
    target_compile_options(edc_chrono INTERFACE /bigobj /EHsc)
  endif()
  set(CHRONO_LINK edc_chrono)
else()
  find_package(Chrono REQUIRED COMPONENTS Vehicle CONFIG)
  set(CHRONO_LINK Chrono::Chrono_core Chrono::Chrono_vehicle)
endif()

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(ED_SRC ${CORE}/src/api.cpp ${CORE}/src/model.cpp ${CORE}/src/tyre.cpp ${CORE}/src/expr.cpp ${CORE}/src/drive.cpp)
set(EDC_SRC src/edc_api.cpp src/edc_car.cpp src/edc_runs.cpp)

# the EastDynamics core: same flags as its own build (bit-for-bit force laws with the 15-DOF DLL on the same compiler)
add_library(edcore_static STATIC ${ED_SRC})
target_include_directories(edcore_static PUBLIC ${CORE}/include ${CORE}/src)
set_target_properties(edcore_static PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_definitions(edcore_static PUBLIC ED_SYSTEM_MATH)
  target_compile_options(edcore_static PRIVATE /O2 /fp:precise)
else()
  set(OLM e_acos s_sin s_cos k_sin k_cos e_rem_pio2 k_rem_pio2 s_tan k_tan s_atan e_atan2 e_asin e_exp e_pow e_log e_log10 e_fmod)
  set(OLM_SRC "")
  foreach(f ${OLM})
    list(APPEND OLM_SRC ${CORE}/third_party/openlibm/src/${f}.c)
  endforeach()
  add_library(edc_olm OBJECT ${OLM_SRC})
  target_include_directories(edc_olm PRIVATE ${CORE}/third_party/openlibm ${CORE}/third_party/openlibm/include ${CORE}/third_party/openlibm/amd64 ${CORE}/third_party/openlibm/src)
  target_compile_definitions(edc_olm PRIVATE __BSD_VISIBLE sin=olm_sin cos=olm_cos tan=olm_tan atan=olm_atan atan2=olm_atan2 asin=olm_asin acos=olm_acos
    exp=olm_exp pow=olm_pow log=olm_log log10=olm_log10 fmod=olm_fmod __kernel_sin=olm_kernel_sin __kernel_cos=olm_kernel_cos __kernel_tan=olm_kernel_tan
    __ieee754_rem_pio2=olm_rem_pio2 __kernel_rem_pio2=olm_kernel_rem_pio2)
  set_target_properties(edc_olm PROPERTIES POSITION_INDEPENDENT_CODE ON C_STANDARD 99)
  target_compile_options(edc_olm PRIVATE -O3 -fno-fast-math -ffp-contract=off -fno-strict-aliasing -w)
  target_sources(edcore_static PRIVATE $<TARGET_OBJECTS:edc_olm>)
  target_compile_options(edcore_static PRIVATE -O3 -fno-fast-math -ffp-contract=off -fno-math-errno)
endif()

add_library(EastDynamicsChrono SHARED ${EDC_SRC})
target_include_directories(EastDynamicsChrono PRIVATE include ${CORE}/include ${CORE}/src)
target_compile_definitions(EastDynamicsChrono PRIVATE EDC_BUILD)
target_link_libraries(EastDynamicsChrono PRIVATE edcore_static ${CHRONO_LINK})
if(NOT MSVC)
  target_compile_options(EastDynamicsChrono PRIVATE -O2 -fvisibility=hidden -Wall -Wno-unused-variable -Wno-unused-but-set-variable)
  if(NOT APPLE)
    target_link_options(EastDynamicsChrono PRIVATE -Wl,--exclude-libs,ALL)
  endif()
endif()
if(WIN32)
  set_target_properties(EastDynamicsChrono PROPERTIES PREFIX "")
endif()

add_executable(edc_test tests/edc_test.cpp)
target_include_directories(edc_test PRIVATE include)
target_link_libraries(edc_test PRIVATE EastDynamicsChrono)
