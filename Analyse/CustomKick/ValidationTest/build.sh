#!/usr/bin/env bash
# build.sh - build and run the CustomKick fuzz test for every robot offset set.
#
# Layout expected (Analyse/ sits next to PlatformIO/):
#   <repo>/Analyse/build.sh                       <- this file
#   <repo>/PlatformIO/CheapBrowser/src, lib/glm   <- firmware sources
#
# Usage:
#   bash build.sh                           # robots 0..5, default settings
#   bash build.sh --seed 7 --iterations 100000
#   ROBOTS="3" bash build.sh                # only robot 3
#   PROJECT=/path/to/CheapBrowser bash build.sh
#
# All arguments are forwarded to the test program (see: fuzz_customkick --help).
# For every robot a copy of config.h with the matching ROBOT_NO is generated in
# build/robotN/ - the original config.h is never touched.
# Exit code: 0 = all robots passed, 1 = at least one failure, 2 = build problem.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT="${PROJECT:-$HERE/../../../PlatformIO/CheapBrowser}"
CXX="${CXX:-g++}"
ROBOTS="${ROBOTS:-0 1 2 3 4 5}"
BUILD="$HERE/build"

if [ ! -f "$PROJECT/src/config.h" ] || [ ! -f "$PROJECT/src/IK/CustomKickMovement.h" ]; then
  echo "error: cannot find src/config.h and src/IK/CustomKickMovement.h in: $PROJECT" >&2
  echo "       set PROJECT=/path/to/PlatformIO/CheapBrowser" >&2
  exit 2
fi
if [ ! -d "$PROJECT/lib/glm" ]; then
  echo "error: cannot find GLM in $PROJECT/lib/glm" >&2
  exit 2
fi

mkdir -p "$BUILD"
SUMMARY="./summary.txt"
: >"$SUMMARY"
overall=0

for n in $ROBOTS; do
  dir="$BUILD/robot$n"
  mkdir -p "$dir"

  # same config.h, only ROBOT_NO replaced -> OffsetAngles of robot n
  sed -E "s/^(#define ROBOT_NO )[0-9]+/\1$n/" "$PROJECT/src/config.h" >"$dir/config.h"
  if ! grep -q "^#define ROBOT_NO $n\$" "$dir/config.h"; then
    echo "error: could not patch ROBOT_NO in config.h (line format changed?)" >&2
    exit 2
  fi

  # -std=gnu++11 mirrors the ESP32 toolchain (GCC 8.4).
  # -isystem keeps third-party warnings out; -Wno-unused-variable hides the
  # existing unused variables in kinematics.h (not part of this test).
  if ! "$CXX" -std=gnu++11 -O2 -Wall -Wextra -Wno-unused-variable \
    -I"$dir" -I"$HERE" -I"$PROJECT/src" -isystem "$PROJECT/lib/glm" \
    "$HERE/fuzz_customkick.cpp" -o "$dir/fuzz_customkick"; then
    echo "error: build failed for robot $n" >&2
    exit 2
  fi

  "$dir/fuzz_customkick" ${@+"$@"} | tee "$dir/output.txt"
  rc=${PIPESTATUS[0]}
  grep '^RESULT' "$dir/output.txt" >>"$SUMMARY"
  if [ "$rc" -ne 0 ]; then overall=1; fi
  echo
done

echo "================ SUMMARY ================"
cat "$SUMMARY"
if [ "$overall" -eq 0 ]; then echo "ALL ROBOTS PASSED"; else echo "AT LEAST ONE ROBOT FAILED"; fi
exit "$overall"
