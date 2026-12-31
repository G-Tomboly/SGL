#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
if command -v javac >/dev/null; then compiler=(javac --release 17); else compiler=(java -m jdk.compiler/com.sun.tools.javac.Main -source 17 -target 17); fi
"${compiler[@]}" -d "$tmp" src/main/java/frc/robot/sharks/simulation/MapleOdometryClock.java \
    src/test/java/frc/robot/sharks/simulation/MapleTimingChecks.java
java -cp "$tmp" frc.robot.sharks.simulation.MapleTimingChecks
