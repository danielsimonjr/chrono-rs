#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-contact-mesh-load.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from ChLoadContactSurfaceMesh on a ChContactSurfaceMesh that AddFacesFromBoundary
# builds from a ChElementTetraCorot_4 (xyz nodes 0-3, node 2 fixed) and a ChElementShellReissner4 (xyzrot
# nodes 4-7), with speed offsets set by hand. Rows:
#  0, node, kind (0 xyz, 1 xyzrot), position (3), speed (3), speed offset, fixed
#  1, triangle, kind (0 xyz, 1 xyzrot), node indices (3): GetTrianglesXYZ, then GetTrianglesXYZRot
#  2, vertices, triangles, then OutputSimpleMesh: positions, speeds, triangles
#  3 + call, force count, per GetForces entry node index and force, then R (36) of ComputeQ and
#     LoadIntLoadResidual_F with c = 1.5, after InputSimpleForces (call 0) and SetContactMesh (call 1)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/load.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLoadContactSurfaceMesh.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using namespace chrono::fea;

static bool first = true;
void N(double x) {
    std::cout << (first ? "" : ",") << x;
    first = false;
}
void End() {
    std::cout << '\n';
    first = true;
}
void V(const ChVector3d& v) {
    N(v.x());
    N(v.y());
    N(v.z());
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    std::vector<std::shared_ptr<ChNodeFEAbase>> all;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> xyz;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rot;
    const ChVector3d p[8] = {{0, 0, 0}, {1, 0.1, 0}, {0.2, 1, 0.1}, {0.3, 0.2, 1}, {2, 0, 0}, {3, 0, 0.1}, {3, 1, 0}, {2, 1.1, 0}};
    const unsigned int ow[8] = {0, 3, 6, 9, 12, 18, 24, 30};
    for (int i = 0; i < 8; ++i) {
        std::shared_ptr<ChNodeFEAbase> b;
        ChVector3d v(0.1 * i, -0.2 + 0.05 * i, 0.3 - 0.1 * i);
        if (i < 4) {
            auto n = chrono_types::make_shared<ChNodeFEAxyz>(p[i]);
            n->SetPosDt(v);
            n->SetFixed(i == 2);
            xyz.push_back(n);
            b = n;
        } else {
            auto n = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p[i]));
            n->SetPosDt(v);
            rot.push_back(n);
            b = n;
        }
        mesh->AddNode(b);
        b->NodeSetOffsetVelLevel(ow[i]);
        all.push_back(b);
        N(0);
        N(i);
        N(i < 4 ? 0 : 1);
        V(p[i]);
        V(v);
        N(ow[i]);
        N(i == 2);
        End();
    }
    auto tet = chrono_types::make_shared<ChElementTetraCorot_4>();
    tet->SetNodes(xyz[0], xyz[1], xyz[2], xyz[3]);
    mesh->AddElement(tet);
    auto shell = chrono_types::make_shared<ChElementShellReissner4>();
    shell->SetNodes(rot[0], rot[1], rot[2], rot[3]);
    mesh->AddElement(shell);
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    auto surface = chrono_types::make_shared<ChContactSurfaceMesh>(mat);
    mesh->AddContactSurface(surface);
    surface->AddFacesFromBoundary(*mesh);
    auto id = [&](std::shared_ptr<ChNodeFEAbase> n) {
        for (int k = 0; k < (int)all.size(); ++k)
            if (all[k] == n)
                return k;
        return -2;
    };
    int k = 0;
    for (auto& t : surface->GetTrianglesXYZ()) {
        N(1); N(k++); N(0);
        for (int j = 0; j < 3; ++j) N(id(t->GetNode(j)));
        End();
    }
    for (auto& t : surface->GetTrianglesXYZRot()) {
        N(1); N(k++); N(1);
        for (int j = 0; j < 3; ++j) N(id(t->GetNode(j)));
        End();
    }
    ChLoadContactSurfaceMesh load(surface);
    std::vector<ChVector3d> vp, vv;
    std::vector<ChVector3i> tri;
    load.OutputSimpleMesh(vp, vv, tri);
    N(2); N(vp.size()); N(tri.size());
    for (auto& x : vp) V(x);
    for (auto& x : vv) V(x);
    for (auto& t : tri) { N(t.x()); N(t.y()); N(t.z()); }
    End();
    auto dump = [&](int call) {
        ChLoadBase& base = load;
        base.ComputeQ(nullptr, nullptr);
        ChVectorDynamic<> R(36);
        R.setZero();
        base.LoadIntLoadResidual_F(R, 1.5);
        N(3 + call);
        N(load.GetForces().size());
        for (auto& f : load.GetForces()) {
            auto loader = std::static_pointer_cast<ChLoaderNodeXYZ>(f->loader);
            N(id(std::dynamic_pointer_cast<ChNodeFEAbase>(loader->GetLoadable())));
            V(loader->GetForce());
        }
        for (int i = 0; i < R.size(); ++i) N(R(i));
        End();
    };
    std::vector<ChVector3d> forces;
    std::vector<int> ind;
    const int nv = (int)vp.size();
    for (int i = 0; i < nv + 2; ++i) {
        forces.push_back(ChVector3d(1.0 + i, -0.5 * i, 0.25 * i * i));
        ind.push_back(i < nv ? nv - 1 - i : (i == nv ? -1 : nv + 3));
    }
    forces.push_back(ChVector3d(7, 8, 9));
    ind.push_back(0);
    load.InputSimpleForces(forces, ind);
    dump(0);
    load.SetContactMesh(surface);
    dump(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/load.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/load"
"$out/load" > "$out/cpp.csv"
