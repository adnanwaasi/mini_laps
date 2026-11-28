#!/usr/bin/env bash
# Build (if needed) with g++ and launch F1 Hotlap on Linux or macOS.
# Extra arguments are passed to the game. Set CXX to use another compiler.
set -euo pipefail

cd "$(dirname "$0")"

cxx=${CXX:-g++}
src=src/main.cpp
bin=build/f1_hotlap  # save files live next to the binary, so keep it in build/

if [ "$(uname -s)" = Darwin ]; then
    hint="xcode-select --install && brew install sdl2"
else
    hint="sudo pacman -S gcc sdl2 (or your distro's equivalent)"
fi

if ! command -v "$cxx" >/dev/null; then
    echo "$cxx not found - install it first (e.g. $hint)" >&2
    exit 1
fi

if pkg-config --exists sdl2 2>/dev/null; then
    sdl_flags=$(pkg-config --cflags --libs sdl2)
elif command -v sdl2-config >/dev/null; then
    sdl_flags=$(sdl2-config --cflags --libs)
else
    echo "SDL2 not found - install it first (e.g. $hint)" >&2
    exit 1
fi

# Rebuild when the binary is missing or older than the source or this script.
if [ ! -x "$bin" ] || [ "$src" -nt "$bin" ] || [ "$0" -nt "$bin" ]; then
    echo "Building $bin with $cxx" >&2
    mkdir -p build
    # shellcheck disable=SC2086  # sdl_flags must split into separate arguments
    "$cxx" -std=c++17 -O2 -Wall -Wextra "$src" $sdl_flags -o "$bin"
fi

exec "./$bin" "$@"
