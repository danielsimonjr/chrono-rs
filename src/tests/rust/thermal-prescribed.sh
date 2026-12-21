#!/usr/bin/env bash
# Usage: bash thermal-prescribed.sh BUILD OUT [chrono_rs.wasm]
# Rows: step, dt, time, heat content, fixed-node bit mask, temperatures[12],
# rates[12], nodal heat residuals[12], Fourier flux xyz per tetrahedron[12].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/thermal-prescribed.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/physics/ChSystemSMC.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using namespace chrono::fea;
using V = ChVectorDynamic<>;

int main() {
    // As in demo_FEA_thermal.cpp, the scalar field is the temperature.
    // Use a layered block with two materials and two switchable end baths.
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::vector<std::shared_ptr<ChNodeFEAxyzP>> nodes;
    for (double x : {0., 0.375, 1.}) for (double z : {0., 0.25}) for (double y : {0., 0.5}) {
        auto node = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(x,y,z));
        node->SetFieldVal(20.);
        mesh->AddNode(node);
        nodes.push_back(node);
    }
    std::vector<std::shared_ptr<ChElementTetraCorot_4_P>> cells;
    std::vector<std::array<int,4>> ids;
    for (int slab : {0,1}) {
        auto material = chrono_types::make_shared<ChContinuumThermal>();
        material->SetThermalConductivity(slab ? 12. : 3.);
        material->SetDensity(slab ? 4. : 2.);
        material->SetSpecificHeatCapacity(slab ? 12. : 8.);
        std::array<int,3> strides{1,2,4};
        do {
            int a = 4*slab, b = a+strides[0], c = b+strides[1], d = a+7;
            auto e = chrono_types::make_shared<ChElementTetraCorot_4_P>();
            e->SetNodes(nodes[a], nodes[b], nodes[c], nodes[d]);
            e->SetMaterial(material);
            ids.push_back({a,b,c,d});
            cells.push_back(e);
            mesh->AddElement(e);
        } while (std::next_permutation(strides.begin(), strides.end()));
    }
    sys.Add(mesh);
    sys.Setup();
    V capacity = V::Zero(12);
    for (int j = 0; j < 12; ++j) {
        ChMatrixDynamic<> C(4,4);
        cells[j]->ComputeKRMmatricesGlobal(C, 0, 1, 0);
        if (!C.isDiagonal()) throw std::runtime_error("non-diagonal heat storage");
        for (int i = 0; i < 4; ++i) capacity[ids[j][i]] += C(i,i);
    }
    if (std::abs(capacity.sum()-4.5) > 1e-13) throw std::runtime_error("unexpected block capacity");
    auto print = [](const V& v) {
        if (!v.allFinite()) throw std::runtime_error("non-finite field");
        for (int i = 0; i < v.size(); ++i) std::cout << ',' << v[i];
    };
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 64; ++step) {
        double dt = step >= 25 && step <= 48 ? 1./32. : 1./64.;
        V old(12), power = V::Zero(12);
        power[0] = 0.125;
        power[5] = step <= 16 ? 1.5 : step <= 24 ? -0.75 : 0;
        power[11] = -0.25;
        int mask = 0;
        for (int i = 0; i < 12; ++i) {
            auto node = nodes[i];
            old[i] = node->GetFieldVal();
            node->SetLoad(power[i]);
            bool left = i < 4 && (step <= 48 || step >= 57);
            bool right = i >= 8 && (step <= 16 || (step >= 33 && step <= 48));
            node->SetFixed(left || right);
            if (!node->IsFixed()) continue;
            mask |= 1 << i;
            if (left) {
                if (step >= 33 && step <= 40) continue;  // hold previous bath
                double t = step <= 16 ? 20 + step/4. : step <= 32 ? 24 - (step-16)/2.
                         : step <= 48 ? 16 + (step-40)/2. : 19 + 0.375*(step-57);
                node->SetFieldVal(t + 0.125*i);
            } else {
                double t = step <= 16 ? 18 + step/8. : 27 - (step-33)/4.;
                node->SetFieldVal(t + 0.125*(i-8));
            }
        }
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("step failed");
        V T(12), rate(12);
        for (int i = 0; i < 12; ++i) {
            T[i] = nodes[i]->GetFieldVal();
            // Fixed nodes are absent from the solver's rate vector. Their
            // storage is based on the actual temperature jump, including resets.
            double change = (T[i]-old[i])/dt;
            rate[i] = nodes[i]->IsFixed() ? change : nodes[i]->GetFieldValDt();
            if (std::abs(rate[i]-change) > 1e-10) throw std::runtime_error("node rate mismatch");
        }
        V reaction = capacity.cwiseProduct(rate)-power;
        V flux(36);
        for (int j = 0; j < 12; ++j) {
            V internal(4);
            cells[j]->ComputeInternalForces(internal);
            for (int i = 0; i < 4; ++i) reaction[ids[j][i]] -= internal[i];
            flux.segment<3>(3*j) = -cells[j]->GetMaterial()->GetConstitutiveMatrix() * cells[j]->GetPgradient();
        }
        double input = power.sum();
        for (int i = 0; i < 12; ++i) {
            if (nodes[i]->IsFixed()) input += reaction[i];
            else if (std::abs(reaction[i]) > 1e-10) throw std::runtime_error("free node residual");
        }
        if (std::abs(capacity.dot(T-old)-input*dt) > 1e-11)
            throw std::runtime_error("energy mismatch");
        std::cout << step << ',' << dt << ',' << sys.GetChTime() << ',' << capacity.dot(T) << ',' << mask;
        print(T);
        print(rate);
        print(reaction);
        print(flux);
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/thermal-prescribed.csv"
cp "$tmp/thermal-prescribed.csv" "$out/"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/thermal_prescribed.mjs" "$3" "$out/thermal-prescribed.csv"
fi
