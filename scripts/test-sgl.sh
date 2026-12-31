#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
base=src/main/java/frc/robot/sharks/sgl
if command -v javac >/dev/null; then compiler=(javac --release 17); else compiler=(java -m jdk.compiler/com.sun.tools.javac.Main -source 17 -target 17); fi
"${compiler[@]}" -d "$tmp" "$base"/{SglConfig,SglGeometry,GamepieceMemory,GamepieceSearch}.java \
    src/test/java/frc/robot/sharks/sgl/SglCoreChecks.java
java -cp "$tmp" frc.robot.sharks.sgl.SglCoreChecks
