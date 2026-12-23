#!/bin/sh
# Compiles the simulation to WebAssembly for the project page. Needs Emscripten, and Eigen's headers in EIGEN.
# Usage: EIGEN=/usr/include/eigen3 tools/build_web.sh <output folder>
set -e
cd "$(dirname "$0")/.."
headers=$(mktemp -d)
ln -s "${EIGEN:-/usr/include/eigen3}/Eigen" "$headers/Eigen"
emcc -O3 -std=c++17 -ffp-contract=off -Iengine/include -isystem "$headers" engine/apps/live_web.cpp engine/src/airframe.cpp engine/src/world.cpp engine/src/estimator.cpp \
  engine/src/controller.cpp engine/src/simulation.cpp \
  -s MODULARIZE=1 -s EXPORT_NAME=DroneEngine -s ALLOW_MEMORY_GROWTH=1 -s FILESYSTEM=0 -s DYNAMIC_EXECUTION=0 -s ENVIRONMENT=web,node \
  -s EXPORTED_FUNCTIONS=_live_create,_live_go,_live_wind,_live_shove,_live_step,_live_state,_live_reach,_live_push,_live_power \
  -s EXPORTED_RUNTIME_METHODS=HEAPF32 -o "$1/drone-engine.js"
rm -r "$headers"
ls -la "$1"/drone-engine.*
