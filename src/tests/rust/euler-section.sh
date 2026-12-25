#!/usr/bin/env bash
# Usage: bash euler-section.sh BUILD OUT (shared Chrono_core with FEA). Writes OUT/euler-section.csv.
# Rows by the first column. Sections 0 to 9: ChBeamSectionEulerSimple (default, rectangle, direct values),
# ChBeamSectionRayleighEasyRectangular and EasyCircular, ChBeamSectionEulerAdvancedGeneric (default, offset),
# ChBeamSectionRayleighAdvancedGeneric (default, SetInertiasPerUnitLength, SetMainInertiasInMassReference).
# 1: section, artificial factor, mode (0 all, 1 no Ri, 2 no Ki, 3 numerical), w, alpha, a (local), then the 6x6 M, Ri,
#    Ki, the quadratic wrench and ComputeInertialForce.
# 2: section, EA, GJ, EIyy, EIzz, rotation, Cy, Cz, Sy, Sz, mass per length, Jxx, damping alpha and beta.
# 3: step, then Area, Iyy, Izz, J, Ksy, Ksz, E, G, density after each setter.
# 4: mu, My, Mz, Jmyy, Jmzz, phi, then Jyy, Jzz, Jyz of the reference line and GetMainInertiasInMassReference.
# 5: section, factor, mode, step, four nodes (p, q, v, local w), the end forces of three elements and the 12x12
#    M + dt R + dt^2 K of the middle one, for a free beam with a spin.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/euler-section.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;
using std::cout;

void vec(const ChVector3d& a) { cout << ',' << a.x() << ',' << a.y() << ',' << a.z(); }
template <class M> void mat(const M& m) {
    for (int i = 0; i < m.rows(); ++i) for (int j = 0; j < m.cols(); ++j) cout << ',' << m(i, j);
}

std::shared_ptr<ChBeamSectionEuler> make(int id, double factor, int mode) {
    std::shared_ptr<ChBeamSectionEuler> out;
    const double E = 2e7, G = 8e6, mu = 1.125, y = .007, z = -.004;
    if (id <= 2) {
        auto s = std::make_shared<ChBeamSectionEulerSimple>();
        if (id) { s->SetYoungModulus(E); s->SetShearModulus(G); s->SetDensity(1250.); }
        if (id == 1) s->SetAsRectangularSection(.04, .025);
        if (id == 2) { s->SetArea(9e-4); s->SetIyy(7e-8); s->SetIzz(1.2e-7); s->SetJ(1.5e-7); }
        out = s;
    } else if (id == 3) {
        out = std::make_shared<ChBeamSectionRayleighEasyRectangular>(.04, .025, E, G, 1250.);
    } else if (id == 4) {
        out = std::make_shared<ChBeamSectionRayleighEasyCircular>(.035, E, G, 1250.);
    } else if (id == 5) {
        out = std::make_shared<ChBeamSectionEulerAdvancedGeneric>();
    } else if (id == 6) {
        auto s = std::make_shared<ChBeamSectionEulerAdvancedGeneric>(
            18000., 1.2, 1.35, 2.5, .37, .004, -.007, -.01, .003, mu, 1., y, z);
        s->SetInertiaJxxPerUnitLength(.0004);
        out = s;
    } else {
        auto s = std::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
        if (id > 7) {
            s = std::make_shared<ChBeamSectionRayleighAdvancedGeneric>(
                18000., 1.2, 1.35, 2.5, .37, .004, -.007, -.01, .003, mu, 1., 1., 0., y, z);
            if (id == 8) s->SetInertiasPerUnitLength(.00012, .00021, -.00006);
            else s->SetMainInertiasInMassReference(.0001, .00016, .42);
        }
        out = s;
    }
    out->SetRayleighDamping(id ? .004 : .01, id ? .5 : 0.);
    if (factor != 1. / 500) out->SetArtificialJyyJzzFactor(factor);
    if (out->GetArtificialJyyJzzFactor() != factor) throw std::runtime_error("factor");
    out->compute_inertia_damping_matrix = mode != 1;
    out->compute_inertia_stiffness_matrix = mode != 2;
    out->compute_Ri_Ki_by_num_diff = mode == 3;
    return out;
}

void inertia(int id, double factor, int mode) {
    auto s = make(id, factor, mode);
    const ChVector3d w(1.5, -2.25, 3.), alpha(-4., 5.5, 2.5), a(3., -1.25, 6.);
    ChMatrix66d M, Ri, Ki;
    ChVector3d f, t;
    cout << "1," << id << ',' << factor << ',' << mode;
    vec(w); vec(alpha); vec(a);
    s->ComputeInertiaMatrix(M);
    s->ComputeInertiaDampingMatrix(Ri, w);
    s->ComputeInertiaStiffnessMatrix(Ki, w, alpha, a);
    mat(M); mat(Ri); mat(Ki);
    s->ComputeQuadraticTerms(f, t, w);
    vec(f); vec(t);
    s->ComputeInertialForce(f, t, w, alpha, a);
    vec(f); vec(t);
    cout << '\n';
}

void motion(int id, double factor, int mode) {
    ChSystemSMC sys;
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto mesh = std::make_shared<ChMesh>();
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, make(id, factor, mode), 3, VNULL, ChVector3d(.5, .25, -.25), VECT_Z);
    auto& nodes = builder.GetLastBeamNodes();
    sys.Add(mesh);
    constexpr double dt = 1. / 512;
    for (int step = 0; step <= 12; ++step) {
        if (step) sys.DoStepDynamics(dt);
        else {
            for (auto& n : nodes) n->SetAngVelLocal({12., -7., 9.});
            sys.Setup();
            sys.Update();
        }
        if (step % 4) continue;
        cout << "5," << id << ',' << factor << ',' << mode << ',' << step;
        for (auto& n : nodes) {
            auto q = n->GetRot();
            vec(n->GetPos());
            cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vec(n->GetPosDt());
            vec(n->GetAngVelLocal());
        }
        for (auto& e : builder.GetLastBeamElements()) {
            ChVectorDynamic<> f(12);
            e->ComputeInternalForces(f);
            mat(f);
        }
        ChMatrixDynamic<> H(12, 12);
        builder.GetLastBeamElements()[1]->ComputeKRMmatricesGlobal(H, dt * dt, dt, 1.);
        mat(H);
        cout << '\n';
    }
}

int main() {
    cout << std::setprecision(17);
    const double factors[] = {1. / 500, 0., .01};
    for (int id = 0; id < 10; ++id) {
        for (double f : factors) inertia(id, f, 0);
        for (int mode = 1; mode < 4; ++mode) inertia(id, .01, mode);
    }
    for (int id = 0; id < 10; ++id) {
        auto s = make(id, 1. / 500, 0);
        cout << "2," << id << ',' << s->GetAxialRigidity() << ',' << s->GetTorsionRigidityX() << ','
             << s->GetBendingRigidityY() << ',' << s->GetBendingRigidityZ() << ',' << s->GetSectionRotation() << ','
             << s->GetCentroidY() << ',' << s->GetCentroidZ() << ',' << s->GetShearCenterY() << ','
             << s->GetShearCenterZ() << ',' << s->GetMassPerUnitLength() << ',' << s->GetInertiaJxxPerUnitLength()
             << ',' << s->GetRayleighDampingAlpha() << ',' << s->GetRayleighDampingBeta() << '\n';
    }
    ChBeamSectionEulerSimple s;
    for (int step = 0; step < 14; ++step) {
        if (step == 1) s.SetAsRectangularSection(.04, .025);
        if (step == 2) s.SetYoungModulus(2e7);
        if (step == 3) s.SetShearModulusFromPoisson(.1);
        if (step == 4) s.SetAsRectangularSection(.02, .05);
        if (step == 5) s.SetAsCircularSection(.035);
        if (step == 6) s.SetShearModulus(8e6);
        if (step == 7) s.SetDensity(1250.);
        if (step == 8) s.SetArea(9e-4);
        if (step == 9) s.SetIyy(7e-8);
        if (step == 10) s.SetIzz(1.2e-7);
        if (step == 11) s.SetJ(1.5e-7);
        if (step == 12) s.SetKsy(.7);
        if (step == 13) s.SetKsz(.9);
        cout << "3," << step << ',' << s.GetArea() << ',' << s.GetIyy() << ',' << s.GetIzz() << ',' << s.GetJ() << ','
             << s.GetKsy() << ',' << s.GetKsz() << ',' << s.GetYoungModulus() << ',' << s.GetShearModulus() << ','
             << s.GetDensity() << '\n';
    }
    const double cases[][6] = {{1.125, .007, -.004, .0001, .00016, .42}, {1.125, .007, -.004, .00016, .0001, .42},
                               {2., .05, .03, .01, .01, .7},             {2., 0., 0., .25, .25, .7},
                               {2., 0., 0., .25, .5, -1.1}};
    for (auto& c : cases) {
        ChBeamSectionRayleighAdvancedGeneric r;
        r.SetMassPerUnitLength(c[0]);
        r.SetCenterOfMass(c[1], c[2]);
        r.SetArtificialJyyJzzFactor(0.);
        r.SetMainInertiasInMassReference(c[3], c[4], c[5]);
        ChMatrix66d M;
        r.ComputeInertiaMatrix(M);
        double a, b, phi;
        r.GetMainInertiasInMassReference(a, b, phi);
        cout << '4';
        for (double v : c) cout << ',' << v;
        cout << ',' << M(4, 4) << ',' << M(5, 5) << ',' << -M(4, 5) << ',' << a << ',' << b << ',' << phi << '\n';
    }
    motion(1, 0., 0);
    motion(2, .01, 0);
    motion(3, 1. / 500, 0);
    motion(6, .01, 0);
    for (int mode = 0; mode < 4; ++mode) motion(8, .01, mode);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/euler-section.csv"
awk '/nan|inf/ {exit 1} END {if (NR!=121) exit 1}' "$out/euler-section.csv"
