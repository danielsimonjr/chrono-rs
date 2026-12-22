#!/usr/bin/env bash
# Usage: bash track-rig-interactive.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Run the real ChTrackTestRigInteractiveDriver through a fixed script of key actions.
# Each row is one run of the same action repeated, then the driver state after the run.
# Headerless cpp.csv:
#   case, posts, delay, action, repeat count, argument,
#   time, started flag, ended flag, throttle, active post, GetPost, post named by the info message,
#   the displacement of each post, the speed of each post.
# Actions: 0 next post, 1 previous post, 2 increase post, 3 decrease post, 4 increase throttle,
#   5 decrease throttle, 6 synchronize at the argument time, 7 set the displacement step, 8 set the throttle step.
# Initialize, Synchronize, SetTimeDelay and GetInfoMessage are reached as the friend class ChTrackTestRig of the
# base class does; the active post index is private and is read with -fno-access-control.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/interactive.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigInteractiveDriver.h"

namespace chrono {
namespace vehicle {
class ChTrackTestRig {
  public:
    static void Init(ChTrackTestRigDriver& d, size_t n) { d.Initialize(n, std::vector<double>(n, 0.0)); }
    static void Sync(ChTrackTestRigDriver& d, double t) { d.Synchronize(t); }
    static void Delay(ChTrackTestRigDriver& d, double s) { d.SetTimeDelay(s); }
    static std::string Message(const ChTrackTestRigDriver& d) { return d.GetInfoMessage(); }
};
}  // namespace vehicle
}  // namespace chrono

using namespace chrono;
using namespace chrono::vehicle;

struct Action {
    int op;
    int count;
    double arg;
};

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    // Synchronize first, so that Started never reads the unset time of the C++ class.
    const std::vector<Action> script = {
        {6, 1, 0.0},   {6, 1, -0.25}, {0, 1, 0},    {0, 1, 0},      {0, 3, 0},     {1, 1, 0},     {1, 6, 0},
        {6, 1, 0.5},   {2, 1, 0},     {2, 100, 0},  {2, 148, 0},    {2, 1, 0},     {2, 1, 0},     {2, 10, 0},
        {6, 1, 0.75},  {3, 1, 0},     {3, 249, 0},  {3, 1, 0},      {3, 249, 0},   {3, 1, 0},     {3, 1, 0},
        {3, 7, 0},     {0, 1, 0},     {2, 37, 0},   {4, 1, 0},      {4, 48, 0},    {4, 1, 0},     {4, 1, 0},
        {4, 4, 0},     {5, 1, 0},     {5, 99, 0},   {5, 1, 0},      {5, 1, 0},     {5, 3, 0},     {6, 1, 1.5},
        {7, 1, 0.3},   {2, 1, 0},     {2, 3, 0},    {2, 1, 0},      {7, 1, -0.1},  {2, 4, 0},     {3, 2, 0},
        {8, 1, 0.7},   {4, 1, 0},     {4, 2, 0},    {5, 2, 0},      {5, 1, 0},     {8, 1, 0.0},   {4, 3, 0},
        {7, 1, 0.0},   {3, 5, 0},     {1, 1, 0},    {2, 1, 0},      {7, 1, 2.5},   {3, 1, 0},     {2, 1, 0},
        {1, 2, 0},     {7, 1, 1e-17}, {2, 3, 0},    {6, 1, 0.5000000000000001}, {6, 1, 1e9}};
    int index = 0;
    for (int posts : {1, 2, 5}) {
        for (double delay : {0.0, 0.5}) {
            ChTrackTestRigInteractiveDriver d;
            ChTrackTestRig::Init(d, posts);
            ChTrackTestRig::Delay(d, delay);
            for (const auto& a : script) {
                for (int k = 0; k < a.count; k++) {
                    switch (a.op) {
                        case 0: d.NextPost(); break;
                        case 1: d.PreviousPost(); break;
                        case 2: d.IncreasePost(); break;
                        case 3: d.DecreasePost(); break;
                        case 4: d.IncreaseThrottle(); break;
                        case 5: d.DecreaseThrottle(); break;
                        case 6: ChTrackTestRig::Sync(d, a.arg); break;
                        case 7: d.SetDisplacementDelta(a.arg); break;
                        case 8: d.SetThrottleDelta(a.arg); break;
                    }
                }
                const std::string msg = ChTrackTestRig::Message(d);
                csv << index << ',' << posts << ',' << delay << ',' << a.op << ',' << a.count << ',' << a.arg << ','
                    << d.m_time << ',' << int(d.Started()) << ',' << int(d.Ended()) << ',' << d.GetThrottle() << ','
                    << d.m_current_post << ',' << d.GetPost() << ',' << msg.substr(msg.rfind(' ') + 1);
                for (int i = 0; i < posts; i++) csv << ',' << d.GetDisplacement(i);
                for (int i = 0; i < posts; i++) csv << ',' << d.GetDisplacementSpeed(i);
                csv << '\n';
            }
            index++;
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$here" -I"$build" \
    -isystem "$eigen" "$out/interactive.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core \
    -o "$out/interactive"
"$out/interactive" "$out/cpp.csv"
