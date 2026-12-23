#!/usr/bin/env bash
# Usage: bash src/tests/rust/camera-intrinsics.sh BUILD OUT (a configured Chrono build; nothing is linked)
# GetCameraIntrinsicMatrix of ChCameraSensor and of ChPhysCameraSensor, and the field of view that ChPhysCameraSensor
# derives from its sensor width and focal length. The function bodies are copied from the sensor sources into classes
# that hold only the members that they read. Headerless OUT/camera-intrinsics.csv, nine matrix entries by rows:
#   0,lens,width,height,hFOV,K          ChCameraSensor (lens 0 pinhole, 1 FOV, 2 radial; the C++ ignores it)
#   1,width,height,sensor width,focal length,hFOV,K   ChPhysCameraSensor after SetModelParameters/SetCtrlParameters
set -euo pipefail
build=$(realpath "${1:?Provide the configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/camera-intrinsics.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sensor="$root/src/chrono_sensor/sensors"
# The bodies of the two functions, and the field of view assignment of the physical camera.
sed -n '/^ChMatrix33<float> ChCameraSensor::GetCameraIntrinsicMatrix() {/,/^}/p' "$sensor/ChCameraSensor.cpp" |
    sed 's/ChCameraSensor:://' > "$tmp/camera.inc"
sed -n '/^ChMatrix33<float> ChPhysCameraSensor::GetCameraIntrinsicMatrix() {/,/^}/p' "$sensor/ChPhysCameraSensor.cpp" |
    sed 's/ChPhysCameraSensor:://' > "$tmp/phys.inc"
grep -m1 'm_hFOV = 2.f \* atanf' "$sensor/ChPhysCameraSensor.cpp" > "$tmp/hfov.inc"
for f in camera phys hfov; do test -s "$tmp/$f.inc"; done
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include "chrono/core/ChMatrix33.h"
using namespace chrono;
enum class CameraLensModelType { PINHOLE, FOV_LENS, RADIAL };
struct Camera {
    float m_width, m_height, m_hFOV;
    CameraLensModelType m_lens_model_type;
#include "camera.inc"
};
struct Phys {
    float m_width, m_height, m_hFOV, m_sensor_width, m_focal_length;
    void Fov() {
#include "hfov.inc"
    }
#include "phys.inc"
};
static void Print(const ChMatrix33<float>& k) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) printf(",%.17g", k(i, j));
    printf("\n");
}
int main() {
    const unsigned sizes[][2] = {{640, 480}, {1, 1}, {1280, 720}, {7, 3}, {300, 1000}};
    const float fovs[] = {1.5707964f, 0.25f, 1.0471976f, 2.5f, 3.1f, 0.001f};
    for (int lens = 0; lens < 3; lens++)
        for (auto& s : sizes)
            for (float fov : fovs) {
                Camera c{float(s[0]), float(s[1]), fov, CameraLensModelType(lens)};
                printf("0,%d,%u,%u,%.17g", lens, s[0], s[1], fov);
                Print(c.GetCameraIntrinsicMatrix());
            }
    // The defaults of the constructor, then other sensor widths and focal lengths in metres.
    const float optics[][2] = {{0.013f, 0.012f}, {0.036f, 0.05f}, {0.0062f, 0.0028f}, {0.024f, 0.2f}, {0.01f, 0.001f}};
    for (auto& s : sizes)
        for (auto& o : optics) {
            Phys p{float(s[0]), float(s[1]), 0.f, o[0], o[1]};
            p.Fov();
            printf("1,%u,%u,%.17g,%.17g,%.17g", s[0], s[1], o[0], o[1], p.m_hFOV);
            Print(p.GetCameraIntrinsicMatrix());
        }
}
CPP
"$compiler" -std=c++17 -O2 -ffp-contract=off -I"$root/src" -I"$build" -I"$eigen" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" > "$out/camera-intrinsics.csv"
