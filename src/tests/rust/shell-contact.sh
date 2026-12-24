#!/usr/bin/env bash
# Generate the triangle load and velocity fixture with the original Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/contact.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <array>
#include <memory>
#include "chrono/utils/ChUtilsGeometry.h"
#include "chrono/core/ChMatrix.h"
using namespace chrono;
// Only the three extracted methods are under test. Stand-in nodes
// provide storage so the reference also runs with CH_ENABLE_MODULE_FEA off.
struct Node {
    ChVector3d pos, velocity;
    int offset;
    explicit Node(ChVector3d x) : pos(x) {}
    ChVector3d GetPosDt() const { return velocity; }
    int NodeGetOffsetVelLevel() const { return offset; }
};
struct ChContactTriangleXYZ {
    std::array<std::shared_ptr<Node>,3> m_nodes;
    void ComputeUVfromP(const ChVector3d&, double&, double&);
    ChVector3d GetContactPointSpeed(const ChVector3d&);
    void ContactForceLoadResidual_F(const ChVector3d&, const ChVector3d&, const ChVector3d&, ChVectorDynamic<>&);
};
CPP
sed -n -e '/^void ChContactTriangleXYZ::ComputeUVfromP(/,/^}/p' \
       -e '/^ChVector3d ChContactTriangleXYZ::GetContactPointSpeed(const ChVector3d& abs_point)/,/^}/p' \
       -e '/^void ChContactTriangleXYZ::ContactForceLoadResidual_F(/,/^}/p' \
       "$root/src/chrono/fea/ChContactSurfaceMesh.cpp" >> "$out/contact.cpp"
cat >> "$out/contact.cpp" <<'CPP'

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d vertices[] = {{1,2,3}, {3,2,3}, {1,5,7}};
    const ChVector3d force(4,-2,3);
    const double dt = 1. / 1024.;
    for (double u : {-0.25, 0., 0.25, 1.}) {
        for (double v : {0., 0.5, 1.}) {
            for (double offset : {-0.125, 0., 0.25}) {
                ChVector3d point = vertices[0] + u * ChVector3d(2,0,0) +
                                   v * ChVector3d(0,3,4) + offset * ChVector3d(0,-4,3);
                std::array<std::shared_ptr<Node>,3> nodes;
                for (int i=0; i<3; ++i) {
                    nodes[i] = std::make_shared<Node>(vertices[i]);
                    nodes[i]->offset = 3*i;
                }
                ChContactTriangleXYZ face{nodes};
                ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(9);
                face.ContactForceLoadResidual_F(force, VNULL, point, residual);
                std::cout << point.x() << ',' << point.y() << ',' << point.z();
                // Unit nodal masses, zero initial strain, semi-implicit Euler.
                for (int i=0; i<3; ++i) {
                    ChVector3d load(residual.segment(3*i,3));
                    std::cout << ',' << load.x() << ',' << load.y() << ',' << load.z();
                    nodes[i]->velocity = dt * load;
                    nodes[i]->pos += dt * nodes[i]->velocity;
                }
                const auto speed = face.GetContactPointSpeed(point);
                std::cout << ',' << speed.x() << ',' << speed.y() << ',' << speed.z() << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/contact.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/contact"
"$out/contact" > "$out/shell-contact.csv"
