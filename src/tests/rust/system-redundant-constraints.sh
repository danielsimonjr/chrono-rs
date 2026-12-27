#!/usr/bin/env bash
# Usage: bash system-redundant-constraints.sh BUILD OUT (shared Chrono_core)
# ChSystem::RemoveRedundantConstraints in system-redundant-constraints.txt. For each scene the line "scene S returned N",
# the text of the verbose call, one line "link NAME" with the constrained coordinates (six flags for a ChLinkMateGeneric,
# else the number of constraints) for each link that is left, and one line "body I" with position[3], rotation[4], velocity[3]
# and local angular velocity[3] of each free body after 20 steps of 1 ms with a ChSolverSparseLU.
# Scenes: 0 a four-bar linkage of ChLinkMateRevolute with skew axes (gravity (1, 2, -9.81)); 1 the same with
# ChLinkLockRevolute, after LoadConstraintJacobians, without which the Jacobian of a lock joint is zero there; 2 a body on two ChLinkMateFix at one frame with a ChLinkTSDA and a ChLinkRSDA between it and the
# ground, with remove_links; 3 a body on ChLinkMateGeneric x (J0), then x with a frame turned by 0.05 rad about Z (J1), then
# y z rx ry rz (J2), with a tolerance of 0.1; 4 as 0 with a tolerance of 10, larger than each pivot, and one step only;
# 5 a free body and no link; 6 as 1 without LoadConstraintJacobians.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-redundant-constraints.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 7; scene++) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(1, 2, -9.81));
        sys.SetSolverType(ChSolver::Type::SPARSE_LU);
        auto body = [&](ChVector3d pos) {
            auto b = chrono_types::make_shared<ChBody>();
            b->SetMass(2);
            b->SetInertiaXX(ChVector3d(0.2, 0.3, 0.4));
            b->SetPos(pos);
            sys.AddBody(b);
            return b;
        };
        auto ground = body(VNULL);
        ground->SetFixed(true);
        const ChQuaterniond tilt = QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized());
        std::vector<std::shared_ptr<ChBody>> bars;
        auto add = [&](std::shared_ptr<ChLinkBase> link) {
            link->SetName("J" + std::to_string(sys.GetLinks().size()));
            sys.AddLink(link);
        };
        double tolerance = 1e-6;
        bool remove = false;
        if (scene == 0 || scene == 1 || scene == 4 || scene == 6) {
            // The corners in the plane of the linkage; the axes are its normal.
            const ChVector3d corner[4] = {{0, 0, 0}, {0.3, 1, 0}, {1.5, 1.2, 0}, {1.4, 0, 0}};
            for (int i = 0; i < 3; i++) {
                bars.push_back(body(tilt.Rotate((corner[i] + corner[i + 1]) * 0.5)));
                bars[i]->SetRot(QuatFromAngleAxis(0.4 * i, ChVector3d(3, -1, 2).GetNormalized()));
            }
            for (int i = 0; i < 4; i++) {
                auto first = i < 3 ? bars[i] : ground;
                auto second = i > 0 ? bars[i - 1] : ground;
                const ChFrame<> frame(tilt.Rotate(corner[i]), tilt);
                if (scene == 1 || scene == 6) {
                    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
                    joint->Initialize(first, second, frame);
                    add(joint);
                } else {
                    auto joint = chrono_types::make_shared<ChLinkMateRevolute>();
                    joint->Initialize(first, second, frame);
                    add(joint);
                }
            }
            if (scene == 4)
                tolerance = 10;
        } else {
            auto b = body(ChVector3d(0.5, 0.2, 0.1));
            bars.push_back(b);
            if (scene == 2) {
                remove = true;
                for (int i = 0; i < 2; i++) {
                    auto joint = chrono_types::make_shared<ChLinkMateFix>();
                    joint->Initialize(b, ground, ChFrame<>(VNULL, tilt));
                    add(joint);
                }
                auto spring = chrono_types::make_shared<ChLinkTSDA>();
                spring->Initialize(ground, b, false, VNULL, b->GetPos());
                add(spring);
                auto twist = chrono_types::make_shared<ChLinkRSDA>();
                twist->Initialize(ground, b, ChFrame<>());
                add(twist);
            } else if (scene == 3) {
                tolerance = 0.1;
                const std::array<std::array<bool, 6>, 3> masks = {{{true, false, false, false, false, false},
                                                                   {true, false, false, false, false, false},
                                                                   {false, true, true, true, true, true}}};
                for (int i = 0; i < 3; i++) {
                    const auto& m = masks[i];
                    auto joint = chrono_types::make_shared<ChLinkMateGeneric>(m[0], m[1], m[2], m[3], m[4], m[5]);
                    joint->Initialize(b, ground, ChFrame<>(b->GetPos(), QuatFromAngleZ(i == 1 ? 0.05 : 0)));
                    add(joint);
                }
            }
        }
        if (scene == 1) {
            sys.Setup();
            sys.Update(UpdateFlags::UPDATE_ALL);
            sys.LoadConstraintJacobians();
        }
        const unsigned int count = sys.RemoveRedundantConstraints(remove, tolerance, true);
        std::cout << "scene " << scene << " returned " << count << '\n';
        for (auto& link : sys.GetLinks()) {
            std::cout << "link " << link->GetName();
            if (auto m = std::dynamic_pointer_cast<ChLinkMateGeneric>(link))
                std::cout << ' ' << m->IsConstrainedX() << ' ' << m->IsConstrainedY() << ' ' << m->IsConstrainedZ() << ' '
                          << m->IsConstrainedRx() << ' ' << m->IsConstrainedRy() << ' ' << m->IsConstrainedRz();
            else
                std::cout << ' ' << link->GetNumConstraints();
            std::cout << '\n';
        }
        for (int i = 0; i < (scene == 4 ? 1 : 20); i++)
            sys.DoStepDynamics(1e-3);
        for (size_t i = 0; i < bars.size(); i++) {
            const auto &p = bars[i]->GetPos(), &v = bars[i]->GetPosDt(), w = bars[i]->GetAngVelLocal();
            const auto& q = bars[i]->GetRot();
            std::cout << "body " << i;
            for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()})
                std::cout << ' ' << x;
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" \
    -isystem "$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/system-redundant-constraints.txt"
