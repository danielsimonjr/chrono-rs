#!/usr/bin/env bash
# fea-mesh-reset.sh BUILD OUT: ChMesh::ResetInitialization, SyncCollisionModels, the timers and IsCollisionEnabled of
# the compiled library, for rust/tests/fea_mesh_reset.rs and .mjs. BUILD is a shared build with Chrono_core.
#
# One mesh in a ChSystemSMC with gravity -9.81 m/s² on z and ChTimestepperEulerImplicitLinearized has one element of each kind
# on nodes of its own, in this order: ChElementTetraCorot_4, ChElementBar, ChElementCableANCF, ChElementBeamEuler (built by
# ChBuilderBeamEuler with Y direction z), ChElementShellANCF_3423, ChElementShellANCF_3833, ChElementShellReissner4 and
# ChElementBeamANCF_3243. The first node of each element is fixed. After the first initialization every node moves to
# another state. The first mesh is reset there; the second one is made of new nodes and elements at that state,
# at rest until its first initialization, so its elements have it as their reference.
#
# OUT/fea-mesh-reset.csv, headerless, 17 significant digits:
#   1, node, kind (0 xyz, 1 xyzD, 2 xyzDD, 3 xyzrot, 4 xyzDDD), fixed, position coordinates and velocity coordinates;
#   2, node, kind, fixed, the same in the other state;
#   3, the generalized forces (IntLoadResidual_F, factor 1) of the free nodes in the other state before the reset;
#   4, the same after ResetInitialization and the Setup of the system;
#   10 + k, position coordinates, then velocity coordinates of the free nodes after step k = 1 to 5 of 1e-3 s;
#   5, the generalized forces after a second reset, after step 5;
#   6, those of the second mesh in the other state; 20 + k, its coordinates after step k;
#   7, IsCollisionEnabled, GetTimeInternalForces > 0 and GetTimeJacobianLoad > 0 after the steps, both times after ResetTimers;
#   8, surface, node, position and rotation of its collision model after SyncCollisionModels in the state after the steps:
#      surface 0 of the nodes of the tetrahedron, surface 1 of the nodes of the Euler beam.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/reset.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Row = std::vector<double>;

struct Point {
    int kind;
    bool fixed;
    Row x, v;
};

static const int NP[] = {3, 6, 9, 7, 12};
static const int NV[] = {3, 6, 9, 6, 12};

static void Print(const Row& row) {
    for (size_t i = 0; i < row.size(); ++i)
        std::cout << (i ? "," : "") << row[i];
    std::cout << '\n';
}

static std::vector<Point> Reference() {
    std::vector<Point> all;
    auto add = [&](int kind, bool fixed, Row x) {
        all.push_back({kind, fixed, x, Row(NV[kind], 0.)});
    };
    add(0, true, {0, 0, 0}), add(0, false, {0.4, 0, 0}), add(0, false, {0, 0.4, 0}), add(0, false, {0.1, 0.1, 0.4});
    add(0, true, {1, 0, 0}), add(0, false, {1.5, 0.1, 0});
    add(1, true, {2, 0, 0, 1, 0, 0}), add(1, false, {2.5, 0, 0, 1, 0, 0});
    ChMatrix33<> a;
    a.SetFromAxisX(Vec(0.5, 0.1, 0), Vec(0, 0, 1));
    const ChQuaterniond q = a.GetQuaternion();
    add(3, true, {3, 0, 0, q.e0(), q.e1(), q.e2(), q.e3()}), add(3, false, {3.5, 0.1, 0, q.e0(), q.e1(), q.e2(), q.e3()});
    for (const Vec& p : {Vec(4, 0, 0), Vec(4.3, 0, 0), Vec(4.3, 0.3, 0), Vec(4, 0.3, 0)})
        add(1, p == Vec(4, 0, 0), {p.x(), p.y(), p.z(), 0, 0, 1});
    for (const Vec& p : {Vec(5, 0, 0), Vec(5.3, 0, 0), Vec(5.3, 0.3, 0), Vec(5, 0.3, 0), Vec(5.15, 0, 0), Vec(5.3, 0.15, 0), Vec(5.15, 0.3, 0), Vec(5, 0.15, 0)})
        add(2, p == Vec(5, 0, 0), {p.x(), p.y(), p.z(), 0, 0, 1, 0, 0, 0});
    for (const Vec& p : {Vec(6, 0, 0), Vec(6.3, 0, 0), Vec(6.3, 0.3, 0), Vec(6, 0.3, 0)})
        add(3, p == Vec(6, 0, 0), {p.x(), p.y(), p.z(), 1, 0, 0, 0});
    for (double x : {7., 7.4})
        add(4, x == 7., {x, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1});
    return all;
}

// The other state: small displacements, slopes and rotations, and velocities.
static std::vector<Point> Moved(std::vector<Point> all) {
    double n = 0;
    auto next = [&](double size) { return size * std::sin(1.7 * ++n); };
    for (auto& p : all) {
        if (p.kind == 3) {
            for (int i = 0; i < 3; ++i)
                p.x[i] += next(0.01);
            ChQuaterniond q(p.x[3], p.x[4], p.x[5], p.x[6]), turn;
            const double a = next(0.05), b = next(0.05), c = next(0.05);
            turn.SetFromRotVec(Vec(a, b, c));
            q = turn * q;
            q.Normalize();
            for (int i = 0; i < 4; ++i)
                p.x[3 + i] = q[i];
        } else {
            for (size_t i = 0; i < p.x.size(); ++i)
                p.x[i] += next(0.01);
        }
        for (auto& v : p.v)
            v = next(0.05);
    }
    return all;
}

struct Scene {
    ChSystemSMC sys;
    std::shared_ptr<ChMesh> mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAbase>> nodes;
    std::vector<Point> points;

    template <class T>
    std::shared_ptr<T> Get(int i) {
        return std::dynamic_pointer_cast<T>(nodes[i]);
    }

    void Set(const std::vector<Point>& state) {
        auto vec = [](const Row& r, int i) { return Vec(r[i], r[i + 1], r[i + 2]); };
        for (size_t i = 0; i < state.size(); ++i) {
            const Row &x = state[i].x, &v = state[i].v;
            if (auto n = Get<ChNodeFEAxyzrot>(i)) {
                n->SetPos(vec(x, 0));
                n->SetRot(ChQuaterniond(x[3], x[4], x[5], x[6]));
                n->SetPosDt(vec(v, 0));
                n->SetAngVelLocal(vec(v, 3));
                continue;
            }
            auto a = Get<ChNodeFEAxyz>(i);
            a->SetPos(vec(x, 0)), a->SetPosDt(vec(v, 0));
            if (auto n = Get<ChNodeFEAxyzD>(i))
                n->SetSlope1(vec(x, 3)), n->SetSlope1Dt(vec(v, 3));
            if (auto n = Get<ChNodeFEAxyzDD>(i))
                n->SetSlope2(vec(x, 6)), n->SetSlope2Dt(vec(v, 6));
            if (auto n = Get<ChNodeFEAxyzDDD>(i))
                n->SetSlope3(vec(x, 9)), n->SetSlope3Dt(vec(v, 9));
        }
    }

    Scene(const std::vector<Point>& state) : points(state) {
        sys.SetGravitationalAcceleration(Vec(0, 0, -9.81));
        sys.SetNumThreads(1, 1, 1);
        sys.SetTimestepper(chrono_types::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        for (const auto& p : state) {
            const Vec x(p.x[0], p.x[1], p.x[2]);
            auto d = [&](int k) { return Vec(p.x[k], p.x[k + 1], p.x[k + 2]); };
            std::shared_ptr<ChNodeFEAbase> n;
            if (p.kind == 0)
                n = chrono_types::make_shared<ChNodeFEAxyz>(x);
            else if (p.kind == 1)
                n = chrono_types::make_shared<ChNodeFEAxyzD>(x, d(3));
            else if (p.kind == 2)
                n = chrono_types::make_shared<ChNodeFEAxyzDD>(x, d(3), d(6));
            else if (p.kind == 3)
                n = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(x, ChQuaterniond(p.x[3], p.x[4], p.x[5], p.x[6])));
            else
                n = chrono_types::make_shared<ChNodeFEAxyzDDD>(x, d(3), d(6), d(9));
            n->SetFixed(p.fixed);
            nodes.push_back(n);
            mesh->AddNode(n);
        }
        sys.Add(mesh);

        auto elastic = chrono_types::make_shared<ChContinuumElastic>(2e6, 0.3, 1000.);
        elastic->SetRayleighDampingAlpha(0.1);
        elastic->SetRayleighDampingBeta(0.001);
        auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
        tetra->SetNodes(Get<ChNodeFEAxyz>(0), Get<ChNodeFEAxyz>(1), Get<ChNodeFEAxyz>(2), Get<ChNodeFEAxyz>(3));
        tetra->SetMaterial(elastic);
        mesh->AddElement(tetra);

        auto bar = chrono_types::make_shared<ChElementBar>();
        bar->SetNodes(Get<ChNodeFEAxyz>(4), Get<ChNodeFEAxyz>(5));
        bar->SetArea(1e-4);
        bar->SetDensity(2000.);
        bar->SetYoungModulus(1e7);
        bar->SetRayleighDamping(0.002);
        mesh->AddElement(bar);

        auto rope = chrono_types::make_shared<ChBeamSectionCableANCF>();
        rope->SetDiameter(0.02);
        rope->SetDensity(1500.);
        rope->SetYoungModulus(1e7);
        auto cable = chrono_types::make_shared<ChElementCableANCF>();
        cable->SetNodes(Get<ChNodeFEAxyzD>(6), Get<ChNodeFEAxyzD>(7));
        cable->SetSection(rope);
        cable->SetAlphaDamp(0.003);
        mesh->AddElement(cable);

        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetAsRectangularSection(0.02, 0.03);
        section->SetDensity(1200.);
        section->SetYoungModulus(1e8);
        section->SetShearModulus(4e7);
        section->SetRayleighDamping(0.001, 0.2);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 1, Get<ChNodeFEAxyzrot>(8), Get<ChNodeFEAxyzrot>(9), Vec(0, 0, 1));

        auto shell = chrono_types::make_shared<ChElementShellANCF_3423>();
        shell->SetNodes(Get<ChNodeFEAxyzD>(10), Get<ChNodeFEAxyzD>(11), Get<ChNodeFEAxyzD>(12), Get<ChNodeFEAxyzD>(13));
        shell->SetDimensions(0.3, 0.3);
        shell->AddLayer(0.01, 0., chrono_types::make_shared<ChMaterialShellANCF>(500., 1e6, 0.3));
        shell->AddLayer(0.02, 0.4, chrono_types::make_shared<ChMaterialShellANCF>(700., 2e6, 0.2));
        shell->SetAlphaDamp(0.01);
        mesh->AddElement(shell);

        auto quad = chrono_types::make_shared<ChElementShellANCF_3833>();
        auto at = [&](int i) { return Get<ChNodeFEAxyzDD>(14 + i); };
        quad->SetNodes(at(0), at(1), at(2), at(3), at(4), at(5), at(6), at(7));
        quad->SetDimensions(0.3, 0.3);
        quad->AddLayer(0.02, 0., chrono_types::make_shared<ChMaterialShellANCF>(500., 5e6, 0.3));
        quad->SetAlphaDamp(0.01);
        mesh->AddElement(quad);

        auto iso = chrono_types::make_shared<ChElasticityReissnerIsothropic>(1e6, 0.3, 1.0, 0.1);
        auto material = chrono_types::make_shared<ChMaterialShellReissner>(iso, nullptr, chrono_types::make_shared<ChDampingReissnerRayleigh>(iso, 0.01));
        material->SetDensity(500.);
        auto reissner = chrono_types::make_shared<ChElementShellReissner4>();
        reissner->SetNodes(Get<ChNodeFEAxyzrot>(22), Get<ChNodeFEAxyzrot>(23), Get<ChNodeFEAxyzrot>(24), Get<ChNodeFEAxyzrot>(25));
        reissner->AddLayer(0.01, 0., material);
        mesh->AddElement(reissner);

        auto beam = chrono_types::make_shared<ChElementBeamANCF_3243>();
        beam->SetNodes(Get<ChNodeFEAxyzDDD>(26), Get<ChNodeFEAxyzDDD>(27));
        beam->SetDimensions(0.4, 0.05, 0.04);
        beam->SetMaterial(chrono_types::make_shared<ChMaterialBeamANCF>(800., 1e6, 0.3, 0.85, 0.85));
        beam->SetAlphaDamp(0.01);
        mesh->AddElement(beam);
        // Every node is at rest here: ChElementCableANCF subtracts the damping force of a moving cable for good.
        sys.Setup();
        Set(state);
    }

    void Forces(double id) {
        sys.Setup();
        sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
        R.setZero();
        mesh->IntLoadResidual_F(mesh->GetOffset_w(), R, 1.);
        Row row{id};
        row.insert(row.end(), R.data(), R.data() + R.size());
        Print(row);
    }

    void Steps(double id) {
        for (int k = 1; k <= 5; ++k) {
            sys.DoStepDynamics(1e-3);
            ChState x(sys.GetNumCoordsPosLevel(), &sys);
            ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
            double T;
            mesh->IntStateGather(mesh->GetOffset_x(), x, mesh->GetOffset_w(), v, T);
            Row row{id + k};
            row.insert(row.end(), x.data(), x.data() + x.size());
            row.insert(row.end(), v.data(), v.data() + v.size());
            Print(row);
        }
    }

    void Table(double id, const std::vector<Point>& state) {
        for (size_t i = 0; i < state.size(); ++i) {
            Row row{id, double(i), double(state[i].kind), state[i].fixed ? 1. : 0.};
            row.insert(row.end(), state[i].x.begin(), state[i].x.end());
            row.insert(row.end(), state[i].v.begin(), state[i].v.end());
            Print(row);
        }
    }
};

int main() {
    std::cout << std::setprecision(17);
    const auto reference = Reference();
    const auto moved = Moved(reference);
    Scene a(reference);
    a.Table(1, reference);
    a.Table(2, moved);
    a.Set(moved);
    a.Forces(3);
    a.mesh->ResetInitialization();
    a.Forces(4);
    a.mesh->ResetTimers();
    a.Steps(10);
    Row timers{7, a.mesh->IsCollisionEnabled() ? 1. : 0., a.mesh->GetTimeInternalForces() > 0 ? 1. : 0., a.mesh->GetTimeJacobianLoad() > 0 ? 1. : 0.};
    a.mesh->ResetTimers();
    timers.push_back(a.mesh->GetTimeInternalForces());
    timers.push_back(a.mesh->GetTimeJacobianLoad());
    a.mesh->ResetInitialization();
    a.Forces(5);
    Scene b(moved);
    b.Forces(6);
    b.Steps(20);
    Print(timers);

    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    const int first[] = {0, 8}, count[] = {4, 2};
    for (int s = 0; s < 2; ++s) {
        auto surface = chrono_types::make_shared<ChContactSurfaceNodeCloud>(material);
        a.mesh->AddContactSurface(surface);
        for (int i = 0; i < count[s]; ++i) {
            if (s == 0)
                surface->AddNode(a.Get<ChNodeFEAxyz>(first[s] + i), 0.01);
            else
                surface->AddNode(a.Get<ChNodeFEAxyzrot>(first[s] + i), 0.02);
        }
    }
    a.mesh->SyncCollisionModels();
    for (int s = 0; s < 2; ++s) {
        auto surface = std::static_pointer_cast<ChContactSurfaceNodeCloud>(a.mesh->GetContactSurface(s));
        for (int i = 0; i < count[s]; ++i) {
            ChFrame<> f;
            if (s == 0)
                f = surface->GetNode(i)->GetCollisionModelFrame();
            else
                f = surface->GetNodeRot(i)->GetCollisionModelFrame();
            const Vec p = f.GetPos();
            const ChQuaterniond q = f.GetRot();
            Print({8., double(s), double(first[s] + i), p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3()});
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/reset.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reset"
"$out/reset" > "$out/fea-mesh-reset.csv"
