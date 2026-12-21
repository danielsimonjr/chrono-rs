#!/usr/bin/env bash
# Usage: bash synchrono-wheeled.sh BUILD OUT
# In-process ChFrameMoving owner -> SynPose fields -> ChBodyAuxRef replica.
# No network, SynChrono transport, vehicle model or FlatBuffers build required.
# cpp.csv: node,agent,time,accepted,next,replica time,part (0=chassis),
# owner pos/q/v/omega/a/alpha (19), replica pos/q + message derivatives (21 total).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/state.cpp" <<'CPP'
#include "chrono/physics/ChBodyAuxRef.h"
#include <array>
#include <iomanip>
#include <iostream>
using namespace chrono;

void print(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void print(const ChQuaternion<>& q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

ChFrameMoving<> motion(int node, int part, double t) {
    const double speed = node ? -3 : 2;
    const double side = (part % 2) ? 1 : -1;
    const double spin = part ? -speed*5 : speed;
    ChQuaternion<> q;
    q.SetFromAngleAxis((part == 4 ? 6.25 : 0.) + spin*t + t*t, part ? VECT_Y : VECT_Z);
    ChFrameMoving<> f({speed*t + .5*t*t + (part > 2 ? -1. : 1.),
                       node*4. + (part ? side : 0.), part ? .35 : 1.}, q);
    f.SetPosDt({speed+t, 0., 0.});
    f.SetPosDt2(VECT_X);
    f.SetAngVelParent((part ? VECT_Y : VECT_Z)*(spin + 2*t));
    f.SetAngAccParent((part ? VECT_Y : VECT_Z)*2.);
    return f;
}

int main() {
    std::cout << std::setprecision(17);
    std::array<std::array<ChBodyAuxRef,5>,2> replicas;
    std::array<std::array<ChFrameMoving<>,5>,2> messages;
    double next = 0, timestamp = 0;
    for (double time : {0.,.002,.01,.018,.02,.03,.057,.058,.059,.061,.07}) {
        // SynChronoManager::Synchronize tests time < m_next_sync and
        // advances by one heartbeat per invocation, even on late calls.
        bool send = time >= next;
        if (send) {
            next += .01;
            timestamp = time;
        }
        for (int node = 0; node < 2; ++node) {
            for (int i = 0; i < 5; ++i) {
                const auto f = motion(node,i,time);
                auto& m = messages[node][i];
                auto& replica = replicas[1-node][i];
                if (send) {
                    // SynWheeledVehicleAgent::Update and SynchronizeZombie.
                    m.SetPos(f.GetPos());
                    m.SetRot(f.GetRot());
                    m.SetPosDt(f.GetPosDt());
                    m.SetRotDt(f.GetRotDt());
                    m.SetPosDt2(f.GetPosDt2());
                    m.SetRotDt2(f.GetRotDt2());
                    replica.SetFrameRefToAbs(m);
                }
                std::cout << node << ",1," << time << ',' << send << ',' << next << ',' << timestamp << ',' << i;
                print(f.GetPos()); print(f.GetRot()); print(f.GetPosDt()); print(f.GetAngVelParent());
                print(f.GetPosDt2()); print(f.GetAngAccParent());
                const auto& p = replica.GetFrameRefToAbs();
                print(p.GetPos()); print(p.GetRot()); print(m.GetPosDt()); print(m.GetRotDt());
                print(m.GetPosDt2()); print(m.GetRotDt2());
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/state.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/state"
"$out/state" > "$out/cpp.csv"
