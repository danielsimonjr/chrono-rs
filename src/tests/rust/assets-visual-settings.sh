#!/usr/bin/env bash
# Usage: bash assets-visual-settings.sh BUILD OUT
# The defaults of ChVisualSystem::Settings from the real class, one "name value" line each
# in cpp.txt, 17 digits; camera_vertical as Y or Z.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-visual-settings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/assets/ChVisualSystem.h"

using namespace chrono;

int main() {
    ChVisualSystem::Settings s;
    std::cout << std::setprecision(17);
    std::cout << "render " << s.render << '\n';
    std::cout << "render_fps " << s.render_fps << '\n';
    std::cout << "camera_vertical " << (s.camera_vertical == CameraVerticalDir::Y ? 'Y' : 'Z') << '\n';
    std::cout << "camera_location " << s.camera_location.x() << ' ' << s.camera_location.y() << ' '
              << s.camera_location.z() << '\n';
    std::cout << "camera_target " << s.camera_target.x() << ' ' << s.camera_target.y() << ' ' << s.camera_target.z()
              << '\n';
    std::cout << "enable_shadows " << s.enable_shadows << '\n';
    std::cout << "write_images " << s.write_images << '\n';
    std::cout << "image_type " << s.image_type << '\n';
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.txt"
