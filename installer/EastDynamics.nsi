; EastDynamics installer (NSIS 3, Modern UI 2). Per-machine install into Program Files (administrator rights), so the
; installed binaries sit in a protected folder that standard users cannot modify in place.
; EastDynamics is free and open source (MIT, see LICENSE). Build: makensis installer/EastDynamics.nsi,
; or makensis -DVER=4.3.1 ... (the release workflow passes the tag's version). makensis -DDEV builds a team's dev edition from
; build-dev and dist-dev (./build.sh dev): it installs beside the public build as "EastDynamics Dev".
Unicode true
!include "MUI2.nsh"
!include "LogicLib.nsh"

!ifdef DEV
  !define APP "EastDynamics Dev"
  !define BUILDDIR "build-dev"
  !define EXAMPLES "dist-dev\Examples"
  !define REGNAME "EastDynamicsDev"
  !define PROGID "EastDynamicsDev.Project"
  !define SUFFIX "-dev"
!else
  !define APP "EastDynamics"
  !define BUILDDIR "build"
  !define EXAMPLES "dist\Examples"
  !define REGNAME "EastDynamics"
  !define PROGID "EastDynamics.Project"
  !define SUFFIX ""
!endif
!ifndef VER
  !define VER "4.3.2"
!endif
!define EXE "EastDynamics.exe"
!define CORE "EastDynamicsCore.dll"
!define MBODY "EastDynamicsChrono.dll"
!define CLI "EastDynamicsCli.exe"
!define REG "Software\Microsoft\Windows\CurrentVersion\Uninstall\${REGNAME}"
!define OLDREG "Software\Microsoft\Windows\CurrentVersion\Uninstall\EastLapSimStudio"
!ifndef HOMEPAGE
  !define HOMEPAGE "https://github.com/eastdyn-dev/EastDynamics"
!endif

Name "${APP} ${VER}"
OutFile "..\dist\EastDynamics-${VER}${SUFFIX}-Setup.exe"
InstallDir "$PROGRAMFILES64\${APP}"
InstallDirRegKey HKLM "Software\${APP}" "InstallDir"
RequestExecutionLevel admin
SetCompressor /SOLID lzma
BrandingText "${APP} ${VER}"

!define MUI_ICON "..\resources\app.ico"
!define MUI_UNICON "..\resources\app.ico"
!define MUI_ABORTWARNING
!define MUI_WELCOMEFINISHPAGE_BITMAP "welcome.bmp"
!define MUI_UNWELCOMEFINISHPAGE_BITMAP "welcome.bmp"
!define MUI_HEADERIMAGE
!define MUI_HEADERIMAGE_BITMAP "header.bmp"
!define MUI_HEADERIMAGE_UNBITMAP "header.bmp"
!define MUI_WELCOMEPAGE_TITLE "${APP} ${VER}"
!define MUI_WELCOMEPAGE_TEXT "Vehicle builder, kinematics, lap simulation with NMPC on the 15-DOF vehicle model (C++ simulation core), the multibody car (Project Chrono): K&C rig, kerbs, rough road, transient tests and laps; MoTeC log correlation, a command line and a Python package, MMM, ride and damping, tyre-derived targets, suspension / rocker / A-arm optimisers and the FSAE points estimator.$\r$\n$\r$\nOpen source (MIT), by Eastyn Elcoate. Requires the .NET Framework 4.8 (included with Windows 10 1903+ and Windows 11)."
!ifdef DEV
  !undef MUI_WELCOMEPAGE_TEXT
  !define MUI_WELCOMEPAGE_TEXT "Dev build: starts with the team's car, tracks, tyres and points estimator field, and installs beside the public build as ${APP}. It contains team data: do not share it.$\r$\n$\r$\nRequires the .NET Framework 4.8 (included with Windows 10 1903+ and Windows 11)."
!endif
!define MUI_FINISHPAGE_RUN "$INSTDIR\${EXE}"
!define MUI_FINISHPAGE_SHOWREADME "$INSTDIR\README.md"
!define MUI_FINISHPAGE_SHOWREADME_NOTCHECKED

!define MUI_LICENSEPAGE_TEXT_TOP "EastDynamics is free and open-source software."
!define MUI_LICENSEPAGE_TEXT_BOTTOM "You may use, copy, change and share it under the MIT licence above. Third-party notices are in THIRD-PARTY-NOTICES.md in the install folder."
!define MUI_LICENSEPAGE_BUTTON "&Next >"
!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_LICENSE "..\LICENSE"
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Function .onInit
  ReadRegDWORD $0 HKLM "SOFTWARE\Microsoft\NET Framework Setup\NDP\v4\Full" "Release"
  ${If} $0 < 528040
    MessageBox MB_YESNO|MB_ICONEXCLAMATION "The .NET Framework 4.8 was not found. ${APP} needs it to run.$\r$\n$\r$\nOpen the Microsoft download page now? (You can continue the installation either way.)" IDNO +2
    ExecShell "open" "https://dotnet.microsoft.com/download/dotnet-framework/net48"
  ${EndIf}
FunctionEnd

Section "Install"
  SetShellVarContext all
  ; EastDynamics replaces EastLapSim Studio (the previous name): offer to remove the old copy; projects, parts, results and settings are kept
  ReadRegStr $1 HKCU "${OLDREG}" "UninstallString"
  ReadRegStr $2 HKCU "Software\QUT Motorsport\EastLapSim Studio" "InstallDir"
  ${If} $1 != ""
  ${AndIf} $2 != ""
  ${AndIf} ${FileExists} "$2\Uninstall.exe"
    MessageBox MB_YESNO|MB_ICONQUESTION "EastLapSim Studio (the previous name of this program) is installed.$\r$\n$\r$\nRemove it now? Your projects, parts library, results and settings are kept and used by ${APP}." IDNO oldDone
    ExecWait '"$2\Uninstall.exe" /S _?=$2'
    Delete "$2\Uninstall.exe"
    RMDir "$2"
  ${EndIf}
  oldDone:
  SetOutPath "$INSTDIR"
  File "..\${BUILDDIR}\${EXE}"
  File "..\${BUILDDIR}\${CORE}"
  File "..\${BUILDDIR}\${CLI}"
  ; the multibody engine (Project Chrono, cross-built with native/chrono/build_mingw.sh or built with build_windows.ps1)
  File "..\${BUILDDIR}\${MBODY}"
  File "..\README.md"
  File "/oname=LICENSE.txt" "..\LICENSE"
  File "..\THIRD-PARTY-NOTICES.md"
  File "..\UPDATES.md"
  ; EastDynamics 4.3 dropped licensing: remove what earlier versions left behind
  Delete "$INSTDIR\LICENSING.md"
  Delete "$INSTDIR\PROTECTION.md"
  Delete "$INSTDIR\VALIDATION.md"
  ; FMI 2.0 co-simulation binaries (File > Export > FMU copies them into the .fmu)
  SetOutPath "$INSTDIR\fmu\win64"
  File "..\${BUILDDIR}\fmu\win64\EastDynamicsVehicle.dll"
  SetOutPath "$INSTDIR\fmu\linux64"
  File "..\${BUILDDIR}\fmu\linux64\EastDynamicsVehicle.so"
  SetOutPath "$INSTDIR\python\eastdynamics"
  File "..\python\eastdynamics\*.py"
  SetOutPath "$INSTDIR\python\examples"
  File "..\python\examples\*.py"
  SetOutPath "$INSTDIR\python"
  File "..\python\README.md"
  File "..\python\pyproject.toml"
  SetOutPath "$INSTDIR\Examples"
  File /r "..\${EXAMPLES}\*.*"
  SetOutPath "$INSTDIR"
  WriteUninstaller "$INSTDIR\Uninstall.exe"
  CreateDirectory "$SMPROGRAMS\${APP}"
  CreateShortcut "$SMPROGRAMS\${APP}\${APP}.lnk" "$INSTDIR\${EXE}" "" "$INSTDIR\${EXE}" 0
  CreateShortcut "$SMPROGRAMS\${APP}\Examples.lnk" "$INSTDIR\Examples"
  CreateShortcut "$SMPROGRAMS\${APP}\Uninstall.lnk" "$INSTDIR\Uninstall.exe"
  CreateShortcut "$DESKTOP\${APP}.lnk" "$INSTDIR\${EXE}" "" "$INSTDIR\${EXE}" 0
  ; .eastlap project association (all users)
  WriteRegStr HKLM "Software\Classes\.eastlap" "" "${PROGID}"
  WriteRegStr HKLM "Software\Classes\${PROGID}" "" "${APP} project"
  WriteRegStr HKLM "Software\Classes\${PROGID}\DefaultIcon" "" "$INSTDIR\${EXE},0"
  WriteRegStr HKLM "Software\Classes\${PROGID}\shell\open\command" "" '"$INSTDIR\${EXE}" "%1"'
  WriteRegStr HKLM "Software\${APP}" "InstallDir" "$INSTDIR"
  DeleteRegKey HKCU "Software\QUT Motorsport\EastDynamics" ; key used up to 2.5
  DeleteRegKey /ifempty HKCU "Software\QUT Motorsport"
  WriteRegStr HKLM "${REG}" "DisplayName" "${APP}"
  WriteRegStr HKLM "${REG}" "DisplayVersion" "${VER}"
  WriteRegStr HKLM "${REG}" "Publisher" "Eastyn Elcoate"
  WriteRegStr HKLM "${REG}" "URLInfoAbout" "${HOMEPAGE}"
  WriteRegStr HKLM "${REG}" "DisplayIcon" "$INSTDIR\${EXE}"
  WriteRegStr HKLM "${REG}" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteRegStr HKLM "${REG}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${REG}" "QuietUninstallString" '"$INSTDIR\Uninstall.exe" /S'
  WriteRegDWORD HKLM "${REG}" "NoModify" 1
  WriteRegDWORD HKLM "${REG}" "NoRepair" 1
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, p 0, p 0)'
SectionEnd

Section "Uninstall"
  SetShellVarContext all
  Delete "$INSTDIR\${EXE}"
  Delete "$INSTDIR\${CORE}"
  Delete "$INSTDIR\${MBODY}"
  Delete "$INSTDIR\${CLI}"
  RMDir /r "$INSTDIR\python"
  RMDir /r "$INSTDIR\fmu"
  Delete "$INSTDIR\README.md"
  Delete "$INSTDIR\LICENSE.txt"
  Delete "$INSTDIR\THIRD-PARTY-NOTICES.md"
  Delete "$INSTDIR\UPDATES.md"
  RMDir /r "$INSTDIR\Examples"
  Delete "$INSTDIR\Uninstall.exe"
  RMDir "$INSTDIR"
  RMDir /r "$SMPROGRAMS\${APP}"
  Delete "$DESKTOP\${APP}.lnk"
  DeleteRegKey HKLM "Software\Classes\${PROGID}"
  ; leave .eastlap alone if the other edition (public or dev) owns it now
  ReadRegStr $0 HKLM "Software\Classes\.eastlap" ""
  ${If} $0 == "${PROGID}"
    DeleteRegValue HKLM "Software\Classes\.eastlap" ""
  ${EndIf}
  DeleteRegKey /ifempty HKLM "Software\Classes\.eastlap"
  DeleteRegKey HKLM "${REG}"
  DeleteRegKey HKLM "Software\${APP}"
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, p 0, p 0)'
SectionEnd
