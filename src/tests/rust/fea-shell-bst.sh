#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-shell-bst.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv, one row per output block: case, block code, then
# the values. Case 0 is a ChElementShellBST with its three neighbours, case 1
# one whose second neighbour is missing; both carry two layers (an isotropic
# ChElasticityKirchhoffIsothropic(70, 0.3) of density 1000 and thickness 0.04,
# then an orthotropic (50, 20, 0.25, 8) of density 1500, thickness 0.06 and
# angle 0.4). The nine node positions are listed in rust/tests/fea_shell_bst.rs.
# After ChSystem::Setup the nodes move to positions and speeds of the same
# file. Blocks:
#  0 set-up: area, l0, cM, cI, rI, phi0, Jux, thickness, layer z values, density
#  1 counts: nodes, coordinates, loadable coordinates, field coordinates, sub blocks
#  2 GetStateBlock, then the loadable position and velocity blocks
#  3 ComputeInternalForces, then e, k, n, m and phi
#  4 ComputeKRMmatricesGlobal(1.3, 0.7, 0.2), row major
#  5 ComputeKRMmatricesGlobal(0, 0, 0.5)
#  6 EleIntLoadLumpedMass_Md(c 0.5) into 0.25 per entry with error 0.125, then the error
#  7 at (u, v) = (0.2, 0.3): EvaluateSectionPoint, displacement and rotation, frame point and
#    rotation, EvaluateSectionVelNorm from (1, 2, 3), ComputeNormal
#  8 the two ComputeNF of F (1.5, -2, 0.5) at (0.2, 0.3) and w 0.1: Qi and detJ each
#  9 LoadableStateIncrement of the position block by 0.01 (i + 1) per coordinate
# 10 sub block offsets after NodeSetOffsetVelLevel(7 + 5 i), sizes, activity with node 1 fixed
# 11 shape functions N, Nu, Nv at (0.2, 0.3), Nx and Ny of Jux
# With the offsets and the fixed node of block 10, on vectors of 40 entries (R and Md start at 0.5 and 0.25):
# 12 EleIntLoadResidual_F (c 0.7)
# 13 EleIntLoadResidual_Mv of w_i = 0.1 (i + 1) (c 0.3)
# 14 the qualified ChElementGeneric::EleIntLoadLumpedMass_Md (c 0.5, error 0.125) and its error, then the element's own
# 15 EleIntLoadResidual_F_gravity of g (0.5, -9.81, 1.2) (c 0.6), then ComputeGravityForces
# 16 ComputeMmatrixGlobal
# 17 LoadKRMMatrices(0, 0, 0.4), Update, LoadKRMMatrices(1.1, 0.2, 0.3) (each Kstiffness matrix), SupportsCheckpoint,
#    GetNumCoordsPosLevelActive and GetNodeNumCoordsPosLevelActive(0)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/bst.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::fea;

static int current_case;
static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const ChVector3d& v) { put(v.x()); put(v.y()); put(v.z()); }
static void put(const ChQuaternion<>& q) { put(q.e0()); put(q.e1()); put(q.e2()); put(q.e3()); }
static void emit(int block) {
    std::cout << current_case << "," << block;
    for (double a : row) std::cout << "," << a;
    std::cout << "\n";
    row.clear();
}

int main() {
    std::cout << std::setprecision(17);
    // Reference positions: the main triangle 0, 1, 2 and the far vertices 3, 4, 5 across the edges 1-2, 2-0, 0-1.
    const double ref[6][3] = {{0, 0, 0}, {1, 0, 0.05}, {0.3, 0.9, 0}, {1.2, 0.8, 0.1}, {-0.5, 0.6, -0.1}, {0.5, -0.7, 0.05}};
    const double moved[6][3] = {{0.01, -0.02, 0.03}, {1.05, 0.02, 0.0}, {0.28, 0.95, 0.04}, {1.25, 0.75, 0.3}, {-0.45, 0.62, -0.2}, {0.52, -0.66, 0.15}};
    for (current_case = 0; current_case < 2; current_case++) {
        ChSystemNSC sys;
        auto mesh = chrono_types::make_shared<ChMesh>();
        std::shared_ptr<ChNodeFEAxyz> nodes[6];
        for (int i = 0; i < 6; i++) {
            if (current_case == 1 && i == 4) continue;
            nodes[i] = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(ref[i][0], ref[i][1], ref[i][2]));
            mesh->AddNode(nodes[i]);
        }
        auto iso = chrono_types::make_shared<ChElasticityKirchhoffIsothropic>(70, 0.3);
        auto ortho = chrono_types::make_shared<ChElasticityKirchhoffOrthotropic>(50, 20, 0.25, 8);
        auto mat_a = chrono_types::make_shared<ChMaterialShellKirchhoff>(iso);
        mat_a->SetDensity(1000);
        auto mat_b = chrono_types::make_shared<ChMaterialShellKirchhoff>(ortho);
        mat_b->SetDensity(1500);
        auto el = chrono_types::make_shared<ChElementShellBST>();
        el->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5]);
        el->AddLayer(0.04, 0, mat_a);
        el->AddLayer(0.06, 0.4, mat_b);
        mesh->AddElement(el);
        sys.Add(mesh);
        sys.Setup();
        // 0 set-up
        put(el->area), put(el->l0);
        for (auto& c : el->cM) put(c);
        for (auto& c : el->cI) put(c);
        put(el->rI), put(el->phi0);
        put(el->Jux(0, 0)), put(el->Jux(0, 1)), put(el->Jux(1, 0)), put(el->Jux(1, 1));
        put(el->GetThickness());
        for (double z : el->m_layers_z) put(z);
        put(el->GetDensity());
        emit(0);
        // 1 counts
        put(el->GetNumNodes()), put(el->GetNumCoordsPosLevel()), put(el->GetNodeNumCoordsPosLevel(0)),
            put(el->GetLoadableNumCoordsPosLevel()), put(el->GetLoadableNumCoordsVelLevel()), put(el->GetNumFieldCoords()),
            put(el->GetNumSubBlocks()), put(el->GetNumLayers()), put(el->IsTriangleShell()), put(el->IsTriangleIntegrationNeeded()),
            put(el->IsTrianglePrismIntegrationNeeded());
        emit(1);
        for (int i = 0; i < 6; i++) {
            if (!nodes[i]) continue;
            nodes[i]->SetPos(ChVector3d(moved[i][0], moved[i][1], moved[i][2]));
            nodes[i]->SetPosDt(ChVector3d(0.1 * i, -0.2 + 0.05 * i, 0.3 - 0.1 * i));
        }
        int n = el->GetNumCoordsPosLevel();
        // 2 state blocks
        ChVectorDynamic<> D;
        el->GetStateBlock(D);
        for (int i = 0; i < n; i++) put(D(i));
        ChState x(n, nullptr);
        ChStateDelta w(n, nullptr);
        el->LoadableGetStateBlockPosLevel(0, x);
        el->LoadableGetStateBlockVelLevel(0, w);
        for (int i = 0; i < n; i++) put(x(i));
        for (int i = 0; i < n; i++) put(w(i));
        emit(2);
        // 3 internal forces
        ChVectorDynamic<> F(n);
        el->ComputeInternalForces(F);
        for (int i = 0; i < n; i++) put(F(i));
        put(el->e), put(el->k), put(el->n), put(el->m), put(el->phi);
        emit(3);
        // 4 and 5 KRM
        ChMatrixDynamic<> H(n, n);
        el->ComputeKRMmatricesGlobal(H, 1.3, 0.7, 0.2);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) put(H(i, j));
        emit(4);
        el->ComputeKRMmatricesGlobal(H, 0, 0, 0.5);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) put(H(i, j));
        emit(5);
        // 6 lumped mass: the node offsets of the system
        ChVectorDynamic<> Md(sys.GetNumCoordsVelLevel());
        Md.setConstant(0.25);
        double error = 0.125;
        el->EleIntLoadLumpedMass_Md(Md, error, 0.5);
        for (int i = 0; i < Md.size(); i++) put(Md(i));
        put(error);
        emit(6);
        // 7 section
        ChVector3d p, d, r, vel(1, 2, 3);
        ChQuaternion<> q;
        el->EvaluateSectionPoint(0.2, 0.3, p);
        put(p);
        el->EvaluateSectionDisplacement(0.2, 0.3, d, r);
        put(d), put(r);
        el->EvaluateSectionFrame(0.2, 0.3, p, q);
        put(p), put(q);
        el->EvaluateSectionVelNorm(0.2, 0.3, vel);
        put(vel), put(el->ComputeNormal(0.2, 0.3));
        emit(7);
        // 8 ComputeNF
        ChVectorDynamic<> Fl(3);
        Fl << 1.5, -2, 0.5;
        ChVectorDynamic<> Qi(n);
        double detJ;
        el->ComputeNF(0.2, 0.3, Qi, detJ, Fl, nullptr, nullptr);
        for (int i = 0; i < n; i++) put(Qi(i));
        put(detJ);
        el->ComputeNF(0.2, 0.3, 0.1, Qi, detJ, Fl, nullptr, nullptr);
        for (int i = 0; i < n; i++) put(Qi(i));
        put(detJ);
        emit(8);
        // 9 increment
        ChStateDelta dv(n, nullptr);
        for (int i = 0; i < n; i++) dv(i) = 0.01 * (i + 1);
        ChState xn(n, nullptr);
        el->LoadableStateIncrement(0, xn, x, 0, dv);
        for (int i = 0; i < n; i++) put(xn(i));
        emit(9);
        // 10 sub blocks
        int k = 0;
        for (int i = 0; i < 6; i++)
            if (nodes[i]) nodes[i]->NodeSetOffsetVelLevel(7 + 5 * k++);
        nodes[1]->SetFixed(true);
        for (unsigned int b = 0; b < el->GetNumSubBlocks(); b++)
            put(el->GetSubBlockOffset(b)), put(el->GetSubBlockSize(b)), put(el->IsSubBlockActive(b));
        emit(10);
        // 11 shape functions
        ChElementShellBST::ShapeVector N;
        el->ShapeFunctions(N, 0.2, 0.3);
        for (int i = 0; i < 3; i++) put(N(i));
        el->ShapeFunctionsDerivativeU(N, 0.2, 0.3);
        for (int i = 0; i < 3; i++) put(N(i));
        el->ShapeFunctionsDerivativeV(N, 0.2, 0.3);
        for (int i = 0; i < 3; i++) put(N(i));
        el->ShapeFunctionsDerivativeX(N, el->Jux, 0.2, 0.3);
        for (int i = 0; i < 3; i++) put(N(i));
        el->ShapeFunctionsDerivativeY(N, el->Jux, 0.2, 0.3);
        for (int i = 0; i < 3; i++) put(N(i));
        emit(11);
        auto vec40 = [](double v) { ChVectorDynamic<> r(40); r.setConstant(v); return r; };
        ChVectorDynamic<> R = vec40(0.5);
        el->EleIntLoadResidual_F(R, 0.7);
        for (int i = 0; i < 40; i++) put(R(i));
        emit(12);
        R = vec40(0.5);
        ChVectorDynamic<> wv(40);
        for (int i = 0; i < 40; i++) wv(i) = 0.1 * (i + 1);
        el->EleIntLoadResidual_Mv(R, wv, 0.3);
        for (int i = 0; i < 40; i++) put(R(i));
        emit(13);
        ChVectorDynamic<> Mg = vec40(0.25);
        double err = 0.125;
        el->ChElementGeneric::EleIntLoadLumpedMass_Md(Mg, err, 0.5);
        for (int i = 0; i < 40; i++) put(Mg(i));
        put(err);
        Mg = vec40(0.25);
        err = 0.125;
        el->EleIntLoadLumpedMass_Md(Mg, err, 0.5);
        for (int i = 0; i < 40; i++) put(Mg(i));
        put(err);
        emit(14);
        R = vec40(0.5);
        ChVector3d g(0.5, -9.81, 1.2);
        el->EleIntLoadResidual_F_gravity(R, g, 0.6);
        for (int i = 0; i < 40; i++) put(R(i));
        ChVectorDynamic<> Fg(n);
        el->ComputeGravityForces(Fg, g);
        for (int i = 0; i < n; i++) put(Fg(i));
        emit(15);
        ChMatrixDynamic<> M(n, n);
        el->ComputeMmatrixGlobal(M);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) put(M(i, j));
        emit(16);
        el->LoadKRMMatrices(0, 0, 0.4);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) put(el->Kstiffness().GetMatrix()(i, j));
        el->Update();
        el->LoadKRMMatrices(1.1, 0.2, 0.3);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) put(el->Kstiffness().GetMatrix()(i, j));
        put(el->SupportsCheckpoint()), put(el->GetNumCoordsPosLevelActive()), put(el->GetNodeNumCoordsPosLevelActive(0));
        emit(17);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/bst.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bst"
"$out/bst" > "$out/cpp.csv"
