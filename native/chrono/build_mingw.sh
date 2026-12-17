#!/bin/bash
# Cross-builds the multibody engine, EastDynamicsChrono.dll (Windows x64), on Linux with MinGW-w64 (posix threads):
# fetches Project Chrono at the pinned commit below, builds only its Chrono_core and Chrono_vehicle libraries (static), then
# this folder against them. CI runs it on every build, so the DLL in the installer always matches the model ABI in the source.
#   native/chrono/build_mingw.sh                 builds build/EastDynamicsChrono.dll
#   native/chrono/build_mingw.sh --prebuilt      also refreshes native/prebuilt/win64/EastDynamicsChrono.dll (commit it)
# Needs: git, cmake, ninja, g++-mingw-w64-x86-64 (with the -posix compilers), libeigen3-dev. The Chrono build (~800 files)
# is kept in CHRONO_WORK (default native/chrono/.chrono) and reused while CHRONO_REF does not change (delete it to rebuild).
set -euo pipefail
cd "$(dirname "$0")"
HERE=$PWD
# Project Chrono 11.0.0-beta.2 (the version string inside is 11.0.0). Change both lines together.
CHRONO_REF=${CHRONO_REF:-8f15dbcd35cfeb2ff58ba4cf6a14cad784e58a54}
CHRONO_URL=${CHRONO_URL:-https://github.com/projectchrono/chrono.git}
WORK=${CHRONO_WORK:-$HERE/.chrono}
OUT=${OUT:-$HERE/../../build}
JOBS=${JOBS:-$(nproc)}
EIGEN=${EIGEN3_INCLUDE_DIR:-/usr/include/eigen3}
TC=$HERE/mingw64.cmake

for t in git cmake ninja x86_64-w64-mingw32-g++-posix; do
  command -v $t >/dev/null || { echo "build_mingw.sh: $t not found (apt install git cmake ninja-build g++-mingw-w64-x86-64 libeigen3-dev)"; exit 1; }
done
[ -f "$EIGEN/Eigen/Core" ] || { echo "build_mingw.sh: Eigen not found in $EIGEN (apt install libeigen3-dev, or set EIGEN3_INCLUDE_DIR)"; exit 1; }

# 1. Chrono source at the pinned commit
SRC=$WORK/src BLD=$WORK/build
if [ "$(git -C "$SRC" rev-parse HEAD 2>/dev/null || true)" != "$CHRONO_REF" ]; then
  rm -rf "$SRC" "$BLD"; mkdir -p "$SRC"
  git -C "$SRC" init -q
  # only the sources: Chrono's data/ (models, meshes, textures; 1.2 GB) and demos are not needed
  git -C "$SRC" sparse-checkout set --no-cone '/*' '!/data/' '!/doxygen/' '!/src/demos/'
  git -C "$SRC" fetch -q --depth 1 --filter=blob:none "$CHRONO_URL" "$CHRONO_REF"
  git -C "$SRC" -c advice.detachedHead=false checkout -q FETCH_HEAD
fi
mkdir -p "$SRC/data"   # Chrono's configure copies data/ into the build tree

# 2. Chrono_core and Chrono_vehicle, static, no OpenMP / SIMD (the DLL must run on any x64 Windows machine)
if [ ! -f "$BLD/build.ninja" ]; then
  cmake -S "$SRC" -B "$BLD" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$TC" -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
    -DCH_ENABLE_MODULE_VEHICLE=ON -DBUILD_DEMOS=OFF -DBUILD_BENCHMARKING=OFF -DBUILD_TESTING=OFF \
    -DCH_ENABLE_OPENMP=OFF -DCH_USE_SIMD=OFF -DEIGEN3_INCLUDE_DIR="$EIGEN" -DEigen3_DIR=/usr/share/eigen3/cmake
fi
# (CHRONO_PRUNE=1, as CI sets, then drops the object files so the cached build is the libraries and headers, ~200 MB)
if [ "$(cat "$BLD/.edc-chrono-ref" 2>/dev/null || true)" != "$CHRONO_REF" ]; then
  ninja -C "$BLD" -j"$JOBS" Chrono_core Chrono_vehicle
  echo "$CHRONO_REF" > "$BLD/.edc-chrono-ref"
  if [ "${CHRONO_PRUNE:-0}" = 1 ]; then find "$BLD" -name '*.obj' -delete; fi
fi

# 3. EastDynamicsChrono.dll (the EastDynamics core is compiled in, so its model ABI is the one in native/include/edcore.h)
EDC=$WORK/edc
cmake -S "$HERE" -B "$EDC" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$TC" -DCMAKE_BUILD_TYPE=Release \
  -DCHRONO_SOURCE_DIR="$SRC" -DCHRONO_BUILD_DIR="$BLD" -DEIGEN3_INCLUDE_DIR="$EIGEN" \
  -DCMAKE_SHARED_LINKER_FLAGS="-static -static-libgcc -static-libstdc++ -s -Wl,--no-insert-timestamp" \
  -DCMAKE_EXE_LINKER_FLAGS="-static -static-libgcc -static-libstdc++ -s"
ninja -C "$EDC" -j"$JOBS" EastDynamicsChrono
mkdir -p "$OUT"
cp "$EDC/EastDynamicsChrono.dll" "$OUT/"
python3 -I "$HERE/check_abi.py" "$OUT/EastDynamicsChrono.dll"
if [ "${1:-}" = "--prebuilt" ]; then
  cp "$EDC/EastDynamicsChrono.dll" "$HERE/../prebuilt/win64/"
  echo "Refreshed native/prebuilt/win64/EastDynamicsChrono.dll"
fi
