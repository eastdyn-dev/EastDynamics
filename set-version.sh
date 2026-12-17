#!/bin/bash
# Sets the version everywhere it is written: ./set-version.sh 4.3.1
# (the app and CLI, the installer, the Python package). Commit, then run Actions > Release on GitHub (or push tag v<version>).
set -e
cd "$(dirname "$0")"
V="$1"
[[ "$V" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "usage: ./set-version.sh X.Y.Z"; exit 2; }
sed -i -E "s/AssemblyVersion\(\"[0-9.]+\"\)/AssemblyVersion(\"$V.0\")/; s/AssemblyFileVersion\(\"[0-9.]+\"\)/AssemblyFileVersion(\"$V.0\")/" src/UI/AssemblyInfo.cs
sed -i -E "s/public const string Version = \"[0-9.]+\";/public const string Version = \"$V\";/" src/IO/DaveLap.cs
sed -i -E "s/^  !define VER \"[0-9.]+\"/  !define VER \"$V\"/" installer/EastDynamics.nsi
sed -i -E "s/^version = \"[0-9.]+\"/version = \"$V\"/" python/pyproject.toml
grep -h -E "AssemblyVersion|public const string Version|!define VER|^version =" src/UI/AssemblyInfo.cs src/IO/DaveLap.cs installer/EastDynamics.nsi python/pyproject.toml
