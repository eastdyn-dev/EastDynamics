#!/bin/bash
# Builds the EastDynamics native core: Windows x64 DLL (MinGW-w64, static runtime) and a Linux .so for the tests.
# Transcendentals come from the bundled openlibm (third_party/openlibm), so both builds give identical numbers.
set -e
cd "$(dirname "$0")"
SRC="src/api.cpp src/model.cpp src/tyre.cpp src/expr.cpp src/drive.cpp"
OLM="e_acos s_sin s_cos k_sin k_cos e_rem_pio2 k_rem_pio2 s_tan k_tan s_atan e_atan2 e_asin e_exp e_pow e_log e_log10 e_fmod"
REN="-Dsin=olm_sin -Dcos=olm_cos -Dtan=olm_tan -Datan=olm_atan -Datan2=olm_atan2 -Dasin=olm_asin -Dacos=olm_acos -Dexp=olm_exp -Dpow=olm_pow -Dlog=olm_log -Dlog10=olm_log10 -Dfmod=olm_fmod"
REN="$REN -D__kernel_sin=olm_kernel_sin -D__kernel_cos=olm_kernel_cos -D__kernel_tan=olm_kernel_tan -D__ieee754_rem_pio2=olm_rem_pio2 -D__kernel_rem_pio2=olm_kernel_rem_pio2"
FP="-fno-fast-math -ffp-contract=off -march=x86-64-v2 -mtune=generic"
OPT="-std=c++17 -O3 $FP -fno-math-errno -Wall -Wno-misleading-indentation -fvisibility=hidden"
COPT="-std=c99 -O3 $FP -fno-strict-aliasing -w -Ithird_party/openlibm -Ithird_party/openlibm/include -Ithird_party/openlibm/amd64 -Ithird_party/openlibm/src -D__BSD_VISIBLE $REN"
OUT=${OUT:-../build}
mkdir -p $OUT obj
build() { # $1 = c compiler, $2 = c++ compiler, $3 = object dir, $4 = extra flags
  mkdir -p obj/$3; local objs=""
  for f in $OLM; do $1 $COPT $4 -c third_party/openlibm/src/$f.c -o obj/$3/$f.o; objs="$objs obj/$3/$f.o"; done
  echo "$objs"
}
if [ "$1" != "win" ]; then
  O=$(build gcc g++ linux -fPIC)
  g++ $OPT -fPIC -shared -o $OUT/libEastDynamicsCore.so $SRC $O
fi
if [ "$1" != "linux" ]; then
  O=$(build x86_64-w64-mingw32-gcc x86_64-w64-mingw32-g++ win "")
  x86_64-w64-mingw32-g++ $OPT -shared -static -static-libgcc -static-libstdc++ -s -o $OUT/EastDynamicsCore.dll $SRC $O -Wl,--no-insert-timestamp
fi
# the FMI 2.0 co-simulation binaries (File > Export > FMU copies them into the .fmu): the core and the FMI wrapper in one library
mkdir -p $OUT/fmu/win64 $OUT/fmu/linux64
if [ "$1" != "win" ]; then
  O=$(build gcc g++ linux -fPIC)
  g++ $OPT -fPIC -shared -o $OUT/fmu/linux64/EastDynamicsVehicle.so $SRC fmu/fmu2.cpp $O
fi
if [ "$1" != "linux" ]; then
  O=$(build x86_64-w64-mingw32-gcc x86_64-w64-mingw32-g++ win "")
  x86_64-w64-mingw32-g++ $OPT -shared -static -static-libgcc -static-libstdc++ -s -o $OUT/fmu/win64/EastDynamicsVehicle.dll $SRC fmu/fmu2.cpp $O -Wl,--no-insert-timestamp
fi
