#!/usr/bin/env bash
# Usage: bash loads-body-jacobian.sh BUILD OUT
# ChLoadCustomMultiple::ComputeJacobian of the stiff ChLoadsBody classes in one static state: scene 0
# ChLoadBodyBodyBushingSpherical, 1 ChLoadBodyBodyBushingMate, 2 ChLoadBodyBodyBushingGeneric (coupled 6x6 stiffness
# and damping, neutral force, torque and displacement), 3 ChLoadBodyBodyBushingPlastic inside its yield limits. Body A
# (mass 2) at (0.1, 0.2, 0.3) turned by 0.3 rad about (1, 2, 3), body B (mass 3) at (0.15, 0.18, 0.35) turned by
# -0.5 rad about (0, 1, 1); the load is made at the world frame (0.12, 0.2, 0.33) turned by 0.7 rad about (1, 0, 1).
# Then B is moved by (2, -1, 3) mm and turned by 0.02 rad about (1, 1, 0), and the bodies get velocities and angular
# velocities (set after the rotation). ChLoadBase::Update computes Q, K = -dQ/dx and R = -dQ/dv by forward
# differences of 1e-8; Q is then evaluated again at the state (Update leaves the last perturbed Q).
# Headerless cpp.csv: scene, kind (0 Q, 1 a row of K, 2 a row of R), row, then 12 values with 17 significant digits.
# Coordinates per body: world position (velocity), then rotation (angular velocity) in the body frame.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/loads-body-jacobian.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoadsBody.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

std::shared_ptr<ChBody> body(double mass, ChVector3d pos, double angle, ChVector3d axis) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetPos(pos);
    b->SetRot(QuatFromAngleAxis(angle, axis.GetNormalized()));
    return b;
}

void run(int scene) {
    auto a = body(2, {0.1, 0.2, 0.3}, 0.3, {1, 2, 3});
    auto b = body(3, {0.15, 0.18, 0.35}, -0.5, {0, 1, 1});
    const ChFrame<> mount({0.12, 0.2, 0.33}, QuatFromAngleAxis(0.7, ChVector3d(1, 0, 1).GetNormalized()));
    std::shared_ptr<ChLoadBodyBody> load;
    const ChVector3d k(1e4, 2e4, 3e4), r(10, 20, 30);
    if (scene == 0) {
        load = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(a, b, mount, k, r);
    } else if (scene == 1) {
        load = chrono_types::make_shared<ChLoadBodyBodyBushingMate>(a, b, mount, k, r, ChVector3d(300, 400, 500),
                                                                    ChVector3d(1, 2, 3));
    } else if (scene == 2) {
        ChMatrix66d K, R;
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) {
                K(i, j) = (i == j ? 1e4 * (i + 1) : 100.0 * (i + 1) - 50.0 * j);
                R(i, j) = (i == j ? 10.0 * (i + 1) : 0.5 * (i - j));
            }
        auto generic = chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(a, b, mount, K, R);
        generic->SetNeutralForce({1, -2, 3});
        generic->SetNeutralTorque({0.4, 0.5, -0.6});
        generic->NeutralDisplacement() = ChFrame<>({0.001, -0.002, 0.003}, QuatFromAngleAxis(0.01, ChVector3d(0, 0, 1)));
        load = generic;
    } else {
        load = chrono_types::make_shared<ChLoadBodyBodyBushingPlastic>(a, b, mount, k, r, ChVector3d(1e3, 1e3, 1e3));
    }
    b->SetPos(b->GetPos() + ChVector3d(0.002, -0.001, 0.003));
    b->SetRot(QuatFromAngleAxis(0.02, ChVector3d(1, 1, 0).GetNormalized()) * b->GetRot());
    a->SetPosDt({0.1, -0.2, 0.3});
    a->SetAngVelParent({0.5, 0.1, -0.2});
    b->SetPosDt({-0.3, 0.2, 0.1});
    b->SetAngVelParent({-0.1, 0.4, 0.3});
    load->Update(0, UpdateFlags::UPDATE_ALL);
    const auto* jacobians = load->GetJacobians();
    load->ComputeQ(nullptr, nullptr);
    auto row = [&](int kind, int index, auto values) {
        std::cout << scene << ',' << kind << ',' << index;
        for (int j = 0; j < 12; j++)
            std::cout << ',' << values(j);
        std::cout << '\n';
    };
    row(0, 0, [&](int j) { return load->GetQ()(j); });
    for (int i = 0; i < 12; i++)
        row(1, i, [&](int j) { return jacobians->K(i, j); });
    for (int i = 0; i < 12; i++)
        row(2, i, [&](int j) { return jacobians->R(i, j); });
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
