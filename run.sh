#!/usr/bin/env bash
# Build (if needed) and launch F1 Hotlap. Extra arguments are passed to the game.
set -euo pipefail

cd "$(dirname "$0")"

if ! command -v cmake >/dev/null; then
    echo "cmake not found - install it first (e.g. sudo pacman -S cmake)" >&2
    exit 1
fi

# If the project folder was moved, the old CMake cache points at the old path and
# cmake refuses to run. Drop just the cache - build/ also holds the save files.
cache=build/CMakeCache.txt
if [ -f "$cache" ] && ! grep -qxF "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD" "$cache"; then
    echo "Project moved - regenerating CMake cache" >&2
    rm -rf "$cache" build/CMakeFiles
fi

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build --parallel >/dev/null

exec ./build/f1_hotlap "$@"
