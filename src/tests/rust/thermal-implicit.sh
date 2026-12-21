#!/usr/bin/env bash
# Usage: bash thermal-implicit.sh BUILD OUT [chrono_rs.wasm]
# case,step,dt,time,power1,power4,iterations,residual,thermal_energy,
# temperature[5],reaction[5],heat flux xyz at four Gauss points per cell[2].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/thermal-implicit.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Most multiphysics classes are inline. An FEA build without this optional
# module only needs these two unmodified source files for this fixture.
if [[ $(setting CH_ENABLE_MODULE_FEA_MULTIPHYSICS) != ON ]]; then
    cat > "$tmp/elements.h" <<'CPP'
#include "chrono/fea/multiphysics/ChFieldElement.cpp"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.cpp"
CPP
else
    touch "$tmp/elements.h"
fi
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalNonlinear.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "elements.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::fea;
using V = ChVectorDynamic<>;

void run(int kind) {
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperEulerImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(40);
    stepper->SetAbsTolerances(1e-8);
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    sys.Add(field);
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
    for (auto p : {VECT_X, VECT_Y, VECT_Z, VNULL, -VECT_Z}) {
        auto node = chrono_types::make_shared<ChNodeFEAfieldXYZ>(0.5*p);
        field->AddNode(node);
        nodes.push_back(node);
    }
    const double initial[] = {100,230,300,260,390};
    for (int i=0;i<5;++i) field->NodeData(nodes[i]).T() = initial[i];
    field->NodeData(nodes[0]).SetFixed(true);

    // demo_FEA_multiphysics.cpp temperature table, density and specific heat.
    auto law = chrono_types::make_shared<ChFunctionInterp>();
    law->AddPoint(0,0.16);
    law->AddPoint(250,0.17);
    law->AddPoint(300,0.11);
    const int ids[2][4] = {{0,1,2,3},{1,0,4,3}};
    std::array<std::shared_ptr<ChFieldElementTetrahedron4>,2> cells;
    std::array<std::shared_ptr<ChFEModelThermal>,2> models;
    for (int j=0;j<2;++j) {
        auto model = chrono_types::make_shared<ChFEModelThermal>(field);
        auto material = chrono_types::make_shared<ChMaterial3DThermalNonlinear>();
        material->SetDensity(1000);
        material->SetSpecificHeatCapacity(1.11);
        if (j < kind) material->SetThermalConductivity(law);
        else material->SetThermalConductivity(0.16);
        model->material = material;
        auto e = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        e->SetQuadratureOrder(2);
        e->SetNodes(nodes[ids[j][0]],nodes[ids[j][1]],nodes[ids[j][2]],nodes[ids[j][3]]);
        model->AddElement(e);
        sys.Add(model);
        models[j] = model;
        cells[j] = e;
    }
    sys.Setup();
    for (int step=1;step<=36;++step) {
        double dt = step <= 12 ? 50 : step <= 24 ? 25 : 100;
        V power = V::Zero(5), old(5), T(5), flux(24);
        power[1] = step <= 10 ? 3 : step <= 20 ? -1.5 : 0;
        power[4] = step <= 8 ? -1 : step <= 24 ? 2 : 0;
        for (int i=0;i<5;++i) {
            old[i] = field->NodeData(nodes[i]).T();
            field->NodeData(nodes[i]).Load()[0] = power[i];
        }
        if (!sys.DoStepDynamics(dt) || stepper->GetNumTerminated())
            throw std::runtime_error("nonconvergence");
        for (int i=0;i<5;++i) T[i] = field->NodeData(nodes[i]).T();
        V reaction = -power;
        double energy = 0, change = 0;
        for (int j=0;j<2;++j) {
            auto& m = *models[j];
            auto& data = m.ElementData(cells[j]);
            V internal(4), local(4), delta(4);
            ChMatrixDynamic<> C(4,4);
            m.ElementComputeInternalLoads(cells[j],data,internal);
            m.ElementComputeKRMmatrices(cells[j],data,C,0,0,1);
            for (int i=0;i<4;++i) {
                int id = ids[j][i];
                local[i] = T[id];
                delta[i] = T[id]-old[id];
                flux.segment<3>(12*j+3*i) = data.matpoints_data_aux[i].q_flux.eigen();
            }
            energy += (C*local).sum();
            change += (C*delta).sum();
            V r = C*delta/dt - internal;
            for (int i=0;i<4;++i) reaction[ids[j][i]] += r[i];
        }
        double residual = dt * reaction.tail(4).lpNorm<Eigen::Infinity>();
        if (!(residual < 1e-8) || std::abs(change-dt*(power.sum()+reaction[0])) > 4.1e-8 ||
            !flux.allFinite() || !std::isfinite(energy)) throw std::runtime_error("energy mismatch");
        std::cout << kind << ',' << step << ',' << dt << ',' << sys.GetChTime() << ',' << power[1]
                  << ',' << power[4] << ',' << stepper->GetNumStepIterations() << ',' << residual << ',' << energy;
        for (const auto* vector : {&T, &reaction, &flux})
            for (int i=0;i<vector->size();++i) std::cout << ',' << (*vector)[i];
        std::cout << '\n';
    }
}
int main() {
    std::cout << std::setprecision(17);
    for (int kind : {0,1,2}) run(kind);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/thermal-implicit.csv"
cp "$tmp/thermal-implicit.csv" "$out/"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/thermal_implicit.mjs" "$3" "$out/thermal-implicit.csv"
fi
