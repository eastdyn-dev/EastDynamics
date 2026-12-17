#!/bin/bash
# Builds EastDynamics: the C++ simulation core (native/build.sh: EastDynamicsCore.dll for Windows, a .so for the Linux
# tests) and the .NET Framework 4.8 WinForms app with the Roslyn compiler against Mono's reference assemblies.
#   ./build.sh          everything        ./build.sh ui      the app only        ./build.sh tests   the tests and the CLI
#   ./build.sh dev      everything, plus a team's dev edition (needs the private/dev folder)
# Needs: the .NET SDK (for the Roslyn compiler), Mono's reference assemblies (mono-devel), MinGW-w64 for the C++ core.
set -e
cd "$(dirname "$0")"
if [ "$1" != "ui" ] && [ "$1" != "tests" ] || [ ! -f build/EastDynamicsCore.dll ]; then
  if command -v x86_64-w64-mingw32-g++ >/dev/null; then native/build.sh; else echo "MinGW-w64 not found: the C++ core was not rebuilt"; fi
fi
R=/usr/lib/mono/4.8-api
# the Roslyn compiler from whichever .NET SDK is installed (distro package, Microsoft's installer or a CI runner)
CSC=$(ls ${DOTNET_ROOT:+$DOTNET_ROOT/sdk/*/Roslyn/bincore/csc.dll} /usr/lib/dotnet/sdk/*/Roslyn/bincore/csc.dll /usr/share/dotnet/sdk/*/Roslyn/bincore/csc.dll "$HOME"/.dotnet/sdk/*/Roslyn/bincore/csc.dll 2>/dev/null | sort -V | tail -1)
[ -n "$CSC" ] || { echo "No .NET SDK found (need dotnet and its Roslyn compiler)"; exit 1; }
[ -d "$R" ] || { echo "Mono's reference assemblies not found in $R (install mono-devel)"; exit 1; }
REFS="-r:$R/mscorlib.dll -r:$R/System.dll -r:$R/System.Core.dll -r:$R/System.Xml.dll -r:$R/System.Xml.Linq.dll -r:$R/System.Numerics.dll -r:/usr/lib/mono/4.7.1-api/System.IO.Compression.dll -r:$R/System.IO.Compression.FileSystem.dll -r:$R/Facades/System.Runtime.dll -r:$R/Facades/System.Threading.Tasks.Parallel.dll -r:$R/Facades/System.Collections.dll -r:$R/Facades/System.Linq.dll"
UIREFS="-r:$R/System.Drawing.dll -r:$R/System.Windows.Forms.dll"
CORE=$(find src -name '*.cs' -not -path 'src/UI/*' | sort)
OPTS="-nologo -langversion:latest -nostdlib -noconfig -optimize+ -platform:anycpu -nowarn:CS1591,CS0649,CS0169,CS0414,CS0168,CS0219"
# the app and the command line embed only resources/ (logos, icon and the built-in Calder Park track: no car is built in).
# The tests are tests/*.cs (public); a team checkout with private/tests also gets the validation suite and its data.
RES=""
for f in resources/*; do [ -f "$f" ] && RES="$RES -resource:$f,EastLap.Resources.$(basename "$f")"; done
TESTRES="$RES"; TESTSRC=$(ls tests/*.cs)
if [ -d private/tests ]; then
  TESTSRC="$TESTSRC $(ls private/tests/*.cs)"
  for f in private/tests/resources/* private/tests/resources/tyres/*; do [ -f "$f" ] && TESTRES="$TESTRES -resource:$f,EastLap.Resources.$(basename "$f")"; done
fi
mkdir -p build
# the multibody engine is prebuilt (native/prebuilt: Project Chrono takes a long build of its own)
[ -f build/EastDynamicsChrono.dll ] || cp native/prebuilt/win64/EastDynamicsChrono.dll build/ 2>/dev/null || true
# a DLL that reads another model ABI loads, but the app switches the multibody engine off (rebuild: native/chrono/build_mingw.sh)
if [ -f build/EastDynamicsChrono.dll ] && command -v python3 >/dev/null; then
  python3 -I native/chrono/check_abi.py build/EastDynamicsChrono.dll || echo "warning: build/EastDynamicsChrono.dll does not match the source: the multibody engine will be off"
fi
if [ "$1" != "ui" ]; then
dotnet $CSC $OPTS -target:exe -out:build/EastLapTests.exe $REFS $TESTRES $CORE $TESTSRC
dotnet $CSC $OPTS -target:exe -out:build/EastDynamicsCli.exe $REFS $RES $CORE cli/*.cs
fi
if [ "$1" != "tests" ]; then
UI=$(find src/UI -name '*.cs' | sort)
dotnet $CSC $OPTS -target:winexe -win32icon:resources/app.ico -out:build/EastDynamics.exe $REFS $UIREFS $RES $CORE $UI 2>&1
fi
# ./build.sh dev: also a team's dev edition (needs private/dev, which is not in the repository): the same app compiled with
# -define:TEAM, its private/dev/*.cs and the team's data as resources (private/cars/*.eastlap, private/tyres/fits/*.tir,
# private/tracks/*.csv as Track_<name>.csv, private/dev/resources), into build-dev, and the cars and tyres into dist-dev/Examples.
# QUT Motorsport's private folder is the EastDynamics-team repository, cloned as private/ (its README says how).
# The installer is then: makensis -DDEV installer/EastDynamics.nsi
if [ "$1" = "dev" ]; then
  [ -d private/dev ] || { echo "No private/dev folder: the dev edition needs the team's own data"; exit 1; }
  # arrays, so team file names with spaces (e.g. "QEV7 Rev B.eastlap") reach the compiler as one argument
  DEVRES=(); DEVSRC=()
  for f in private/dev/resources/* private/tests/resources/* private/tests/resources/tyres/* private/cars/*.eastlap private/tyres/fits/*.tir; do [ -f "$f" ] && DEVRES+=("-resource:$f,EastLap.Resources.$(basename "$f")"); done
  for f in private/tracks/*.csv; do [ -f "$f" ] && DEVRES+=("-resource:$f,EastLap.Resources.Track_$(basename "$f")"); done
  for f in private/dev/*.cs private/tests/SampleCar.cs; do [ -f "$f" ] && DEVSRC+=("$f"); done
  mkdir -p build-dev
  dotnet $CSC $OPTS -define:TEAM -target:winexe -win32icon:resources/app.ico -out:build-dev/EastDynamics.exe $REFS $UIREFS $RES "${DEVRES[@]}" $CORE $UI "${DEVSRC[@]}" 2>&1
  for f in EastDynamicsCore.dll EastDynamicsChrono.dll EastDynamicsCli.exe libEastDynamicsCore.so; do [ -f "build/$f" ] && cp "build/$f" build-dev/; done
  [ -d build/fmu ] && cp -r build/fmu build-dev/
  rm -rf dist-dev/Examples && mkdir -p dist-dev/Examples
  for f in private/dev/examples/* private/cars/*.eastlap private/tyres/fits/*.tir; do [ -f "$f" ] && cp "$f" dist-dev/Examples/; done
fi
