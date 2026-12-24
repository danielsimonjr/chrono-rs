#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-point-data.sh BUILD OUT [--consistent] (shared Chrono_core)
# --consistent gives the plastic material the tangent of its return map
# (table field-plastic-newton.csv) in place of the inherited elastic C.
# Headerless cpp.csv, 17 significant digits. The mesh of field-newton.sh (a
# ChFEModelDeformation over two ChFieldElementHexahedron8 and one
# ChFieldElementTetrahedron4 on 13 ChNodeFEAfieldXYZ nodes, the four nodes
# at x = 0 fixed, automatic gravity with 1 point and a nodal load on node
# 10) in a ChSystemNSC with ChSolverSparseLU, with a plastic material that
# keeps its history in the ChFieldData of each integration point.
#
# The framework has no plastic stress class, so the material is written
# here through the hooks that ChMaterial3DStress provides for it:
# CreateMaterialPointData gives each point a ChFieldDataStateless holding
# the committed and trial plastic strain; ComputeStress runs the return map
# of ChContinuumPlasticVonMises on the elastic guess E - committed (E the
# Green-Lagrange strain), keeps committed + flow as the trial and returns
# the elastic stress of E - trial; ComputeUpdateEndStep copies the trial
# into the committed strain; the tangent is the inherited elastic C of
# ChMaterial3DStressStVenant. What is under test is the C++ around it: the
# point data of ChFEModel, the parallel compound ChFieldDataParallel and
# the calls of StateOnEndStep by the solvers.
#
# One row per state:
#   case, kind (0 initial, 1 DoStaticNonlinear with the correction test,
#   2 ChStaticNonLinearAnalysis with SetResidualTolerance, 3 a step of
#   EULER_IMPLICIT, 5 DoStaticLinear, 6 a step of
#   EULER_IMPLICIT_LINEARIZED), step, time, max iterations, tolerance
#   (residual tolerance of kind 2, abstolS of kind 3), dt, load on node
#   10 [3], iterations, converged (1 or 0; kinds 5 and 6 write 1, 1),
#   positions x[39], velocities v[39], residual F[39], then per element
#   (hexahedra 0 and 1 with 8 points, the tetrahedron with 1) and per point
#   the committed plastic strain [6] of each plastic material, in the order
#   A then B of a parallel material, engineering shear, order xx yy zz xy
#   yz xz.
# The residual is IntLoadResidual_F of the system after the commit; it
# overwrites the trials, which no later commit reads because every
# operation evaluates a residual before its end step.
# The norms that decide each Newton test go to stderr.
# Plastic material: E 2e7, nu 0.3, density 100, elastic yield 5e-3.
# Case 0: plastic alone, gravity (0, -9.81, 0); static solves.
# Case 1: parallel (plastic, ViscoNewton 200, 80); 30 EULER_IMPLICIT steps
#   of 1e-2 s, 8 iterations, abstolS 1e-6, load released after step 15.
# Case 2: parallel (ViscoNewton 200, 80, plastic); EULER_IMPLICIT steps
#   with 2 iterations (terminated, accepted) and linearized steps. A
#   static solve is not possible with a viscous material: with Rfactor 0
#   ChFEModelDeformation passes D = nullptr, which
#   ChMaterial3DStressViscoNewton::ComputeTangentModulus dereferences.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
tangent=()
case "${3:-}" in
    --consistent) tangent=(-DCONSISTENT_TANGENT) ;;
    "") ;;
    *) echo "Unknown option $3" >&2; exit 2 ;;
esac
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/points.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

class PlasticData : public ChFieldDataStateless {
  public:
    ChStrainTensor<> committed, trial;
    PlasticData() {
        committed.setZero();
        trial.setZero();
    }
};

class PlasticStress : public ChMaterial3DStressStVenant {
  public:
    ChContinuumPlasticVonMises law;
    PlasticStress(double young, double poisson, double density, double yield)
        : ChMaterial3DStressStVenant(young, poisson, density), law(young, poisson, density, yield, 2 * yield) {
        SetDensity(density);
    }
    void ComputeStress(ChStressTensor<>& S, const ChMatrix33d& F, const ChMatrix33d*, ChFieldData* point,
                       ChElementData*) override {
        ChMatrix33d C = F.transpose() * F;
        ChStrainTensor<> e;
        e.XX() = 0.5 * (C(0, 0) - 1);
        e.YY() = 0.5 * (C(1, 1) - 1);
        e.ZZ() = 0.5 * (C(2, 2) - 1);
        e.SetXY(0.5 * C(0, 1));
        e.SetYZ(0.5 * C(1, 2));
        e.SetXZ(0.5 * C(0, 2));
        auto* data = dynamic_cast<PlasticData*>(point);
        ChStrainTensor<> committed;
        committed.setZero();
        if (data)
            committed = data->committed;
        ChStrainTensor<> guess = e;
        guess -= committed;
        ChStrainTensor<> zero, flow;
        zero.setZero();
        law.ComputeReturnMapping(flow, guess, zero, zero);
        ChStrainTensor<> trial = committed;
        trial += flow;
        ChStrainTensor<> elastic = e;
        elastic -= trial;
        law.ComputeElasticStress(S, elastic);
        if (data)
            data->trial = trial;
    }
#ifdef CONSISTENT_TANGENT
    // K 1x1 + 2 mu t P_dev - 2 mu t n x n with t = |dev(guess - flow)| / |dev guess| and n = dev guess / |dev guess|,
    // where the return map flows; n holds tensor components and the strains are engineering ones. A point that
    // committed its flow lies on the yield surface to rounding: a flow below 1e-10 of the guess counts as none, so
    // rounding does not choose the branch.
    void ComputeTangentModulus(ChMatrixNM<double, 6, 6>& C, ChMatrixNM<double, 6, 6>* D, const ChMatrix33d& F,
                               const ChMatrix33d* l, ChFieldData* point, ChElementData* element) override {
        ChMaterial3DStressStVenant::ComputeTangentModulus(C, D, F, l, point, element);
        auto* data = dynamic_cast<PlasticData*>(point);
        if (!data)
            return;
        ChMatrix33d E = 0.5 * (F.transpose() * F - ChMatrix33d::Identity());
        ChStrainTensor<> guess;
        guess.XX() = E(0, 0);
        guess.YY() = E(1, 1);
        guess.ZZ() = E(2, 2);
        guess.SetXY(E(0, 1));
        guess.SetYZ(E(1, 2));
        guess.SetXZ(E(0, 2));
        guess -= data->committed;
        ChStrainTensor<> zero, flow;
        zero.setZero();
        law.ComputeReturnMapping(flow, guess, zero, zero);
        if (flow.norm() <= 1e-10 * guess.norm())
            return;
        // Voigt order of the framework: xx, yy, zz, yz, xz, xy.
        auto deviator = [](const ChStrainTensor<>& e) {
            double m = (e.XX() + e.YY() + e.ZZ()) / 3;
            ChVectorN<double, 6> d;
            d << e.XX() - m, e.YY() - m, e.ZZ() - m, e.GetYZ(), e.GetXZ(), e.GetXY();
            return d;
        };
        auto length = [](const ChVectorN<double, 6>& d) {
            return std::sqrt(d.head<3>().squaredNorm() + 2 * d.tail<3>().squaredNorm());
        };
        ChStrainTensor<> elastic = guess;
        elastic -= flow;
        ChVectorN<double, 6> n = deviator(guess);
        double size = length(n);
        double t = length(deviator(elastic)) / size;
        n /= size;
        double mu = GetShearModulus();
        double bulk = GetLameFirstParam() + 2 * mu / 3;
        C.setZero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j)
                C(i, j) = bulk + 2 * mu * t * ((i == j ? 1 : 0) - 1.0 / 3);
            C(i + 3, i + 3) = mu * t;
        }
        C -= 2 * mu * t * n * n.transpose();
    }
#endif
    void ComputeUpdateEndStep(ChFieldData* point, ChElementData*, double) override {
        if (auto* data = dynamic_cast<PlasticData*>(point))
            data->committed = data->trial;
    }
    std::unique_ptr<ChFieldData> CreateMaterialPointData() const override { return std::make_unique<PlasticData>(); }
};

// Plastic leaves of a point data tree, A before B.
void leaves(ChFieldData* d, std::vector<PlasticData*>& out) {
    if (auto* p = dynamic_cast<PlasticData*>(d)) {
        out.push_back(p);
        return;
    }
    if (auto* p = dynamic_cast<ChFieldDataParallel*>(d)) {
        leaves(p->data_A.get(), out);
        leaves(p->data_B.get(), out);
    }
}

template <class F>
std::pair<int, int> captured(F f, bool residual_mode) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    std::istringstream lines(text.str());
    std::string line;
    int printed = 0, converged = 0;
    while (std::getline(lines, line)) {
        if (line.find("--- Nonlinear statics iteration") != std::string::npos) {
            ++printed;
            std::cerr << line << '\n';
        }
        if (line.find("+++ Newton procedure converged") != std::string::npos)
            converged = 1;
    }
    return {residual_mode && converged ? printed - 1 : printed, converged};
}

struct Op {
    int kind;
    int iters;
    double tol;
    double dt;
    ChVector3d load;
};

int main() {
    std::cout << std::setprecision(17);
    std::cerr << std::setprecision(6);
    for (int kase = 0; kase < 3; ++kase) {
        ChSystemNSC sys;
        auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
        sys.Add(field);
        auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
        sys.Add(model);
        auto plastic = chrono_types::make_shared<PlasticStress>(2e7, 0.3, 100, 5e-3);
        if (kase == 0) {
            model->material = plastic;
        } else {
            auto visco = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
            visco->SetVolumetricDamping(200);
            visco->SetDeviatoricDamping(80);
            auto p = chrono_types::make_shared<ChMaterial3DStressParallel>();
            if (kase == 1) {
                p->SetMaterialA(plastic);
                p->SetMaterialB(visco);
            } else {
                p->SetMaterialA(visco);
                p->SetMaterialB(plastic);
            }
            p->SetDensity(100);
            model->material = p;
        }
        model->SetAutomaticGravity(true, ChVector3d(0, -9.81, 0), 1);
        std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 2; ++j)
                for (int k = 0; k < 2; ++k)
                    nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(
                        ChVector3d(0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j)));
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1.25, 0.15, 0.12)));
        for (auto& n : nodes)
            field->AddNode(n);
        auto id = [](int i, int j, int k) { return 4 * i + 2 * j + k; };
        std::vector<std::shared_ptr<ChFieldElement>> elements;
        for (int i = 0; i < 2; ++i) {
            auto h = chrono_types::make_shared<ChFieldElementHexahedron8>();
            h->SetNodes({nodes[id(i, 0, 0)], nodes[id(i + 1, 0, 0)], nodes[id(i + 1, 1, 0)], nodes[id(i, 1, 0)],
                         nodes[id(i, 0, 1)], nodes[id(i + 1, 0, 1)], nodes[id(i + 1, 1, 1)], nodes[id(i, 1, 1)]});
            model->AddElement(h);
            elements.push_back(h);
        }
        auto t = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        t->SetNodes(nodes[id(2, 1, 0)], nodes[id(2, 0, 0)], nodes[id(2, 0, 1)], nodes[12]);
        model->AddElement(t);
        elements.push_back(t);
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k)
                field->NodeData(nodes[id(0, j, k)]).SetFixed(true);
        ChVector3d load(0, 0, 0);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto print = [&](const Op& op, int step, int iters, int converged) {
            ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
            R.setZero();
            sys.LoadResidual_F(R, 1.0);
            std::cout << kase << ',' << op.kind << ',' << step << ',' << sys.GetChTime() << ',' << op.iters << ','
                      << op.tol << ',' << op.dt << ',' << load.x() << ',' << load.y() << ',' << load.z() << ','
                      << iters << ',' << converged;
            for (auto& n : nodes) {
                ChVector3d x = field->NodeData(n).GetPos();
                std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
            }
            for (auto& n : nodes) {
                ChVector3d v = field->NodeData(n).GetPosDt();
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
            for (auto& n : nodes) {
                auto& d = field->NodeData(n);
                for (int a = 0; a < 3; ++a)
                    std::cout << ',' << (d.IsFixed() ? 0.0 : R(d.DataGetOffsetVelLevel() + a));
            }
            std::map<ChFieldElement*, std::vector<std::vector<PlasticData*>>> data;
            for (auto it = model->CreateIteratorOnElements(); !it->is_end(); it->next()) {
                auto& points = data[it->get_element().get()];
                for (int i = 0; i < it->get_element()->GetNumMaterialPoints(); ++i) {
                    points.emplace_back();
                    leaves(it->get_data_per_matpoint(i), points.back());
                }
            }
            // Before the first solve ChSystem::Initialize has not created
            // the point data yet (null pointers): the history is empty.
            for (auto& e : elements)
                for (auto& point : data.at(e.get())) {
                    if (point.empty())
                        std::cout << ",0,0,0,0,0,0";
                    for (auto* p : point)
                        std::cout << ',' << p->committed.XX() << ',' << p->committed.YY() << ','
                                  << p->committed.ZZ() << ',' << 2 * p->committed.GetXY() << ','
                                  << 2 * p->committed.GetYZ() << ',' << 2 * p->committed.GetXZ();
                }
            std::cout << '\n';
        };
        sys.Setup();
        sys.Update();
        print({0, 0, 0, 0, load}, 0, 0, 0);
        std::vector<Op> ops;
        if (kase == 0) {
            ops = {
                {1, 40, 0, 0, ChVector3d(0, -400, 0)},     {1, 1, 0, 0, ChVector3d(0, -800, 60)},
                {1, 40, 0, 0, ChVector3d(0, -800, 60)},    {2, 60, 1e-3, 0, ChVector3d(0, -900, 80)},
                {1, 40, 0, 0, ChVector3d(0, 0, 0)},       {2, 3, 1e-12, 0, ChVector3d(0, 0, 0)},
                {5, 1, 0, 0, ChVector3d(0, 400, 0)},       {5, 1, 0, 0, ChVector3d(0, 400, 0)},
                {2, 60, 1e-3, 0, ChVector3d(0, 800, -80)}, {1, 40, 0, 0, ChVector3d(0, 0, 0)},
            };
        } else if (kase == 1) {
            for (int s = 1; s <= 30; ++s)
                ops.push_back({3, 8, 1e-6, 1e-2, ChVector3d(0, s <= 15 ? -800 : 0, s <= 15 ? 100 : 0)});
        } else {
            for (int s = 1; s <= 8; ++s)
                ops.push_back({3, 2, 1e-12, 1e-2, ChVector3d(0, -900, 0)});
            for (int s = 1; s <= 8; ++s)
                ops.push_back({6, 1, 0, 1e-2, ChVector3d(0, s <= 4 ? -900 : 300, 0)});
            for (int s = 1; s <= 2; ++s)
                ops.push_back({6, 1, 0, 1e-2, ChVector3d(0, 0, 0)});
            for (int s = 1; s <= 4; ++s)
                ops.push_back({3, 6, 1e-6, 1e-2, ChVector3d(0, 0, 0)});
        }
        int step = 0;
        for (auto& op : ops) {
            ++step;
            load = op.load;
            field->NodeData(nodes[10]).SetLoad(load);
            std::cerr << "case " << kase << " op " << step << " kind " << op.kind << '\n';
            int iters = 1, converged = 1;
            if (op.kind == 1 || op.kind == 2) {
                std::pair<int, int> r;
                if (op.kind == 1) {
                    r = captured([&] { sys.DoStaticNonlinear(op.iters, true); }, false);
                } else {
                    ChStaticNonLinearAnalysis analysis;
                    analysis.SetMaxIterations(op.iters);
                    analysis.SetResidualTolerance(op.tol);
                    analysis.SetVerbose(true);
                    r = captured([&] { sys.DoStaticAnalysis(analysis); }, true);
                }
                iters = r.first;
                converged = r.second;
            } else if (op.kind == 5) {
                sys.DoStaticLinear();
            } else if (op.kind == 6) {
                sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
                sys.DoStepDynamics(op.dt);
            } else {
                sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
                auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
                stepper->SetMaxIters(op.iters);
                stepper->SetAbsTolerances(op.tol);
                stepper->SetVerbose(true);
                std::ostringstream text;
                auto* old = std::cout.rdbuf(text.rdbuf());
                sys.DoStepDynamics(op.dt);
                std::cout.rdbuf(old);
                std::istringstream lines(text.str());
                std::string line;
                while (std::getline(lines, line))
                    if (line.find("Euler iteration") != std::string::npos)
                        std::cerr << line << '\n';
                iters = stepper->GetNumStepIterations();
                converged = iters < op.iters ? 1 : 0;
            }
            print(op, step, iters, converged);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG "${tangent[@]}" -I"$root/src" -I"$build" -isystem "$eigen" "$out/points.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/points"
"$out/points" > "$out/cpp.csv"
