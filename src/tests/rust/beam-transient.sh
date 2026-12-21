#!/usr/bin/env bash
# Usage: bash beam-transient.sh BUILD OUT [chrono_rs.wasm]
# Linearize actual Chrono beams at rest, then advance with ChTimestepperNewmark.
# Rows: case, step, time, applied tip wrench, tip displacement, velocity,
# acceleration and clamp wrench. All five six-vectors use world XYZ.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/beam-transient.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include <Eigen/Cholesky>
#include <iostream>
#include <iomanip>

using namespace chrono;
using namespace chrono::fea;
using Vector = ChVectorDynamic<>;
using Matrix = ChMatrixDynamic<>;

struct System : ChSystemNSC {
    using ChSystemNSC::Initialize;
};

// The C++ element is corotational. Freeze its three tangent matrices at the
// initial pose, use small world rotation vectors, and eliminate the clamp.
// ChTimestepperNewmark drives this resulting constant-coefficient system.
struct Cantilever : ChIntegrableIIorder {
    static constexpr int n = 18;
    double time = 0;
    Matrix K = Matrix::Zero(n + 6, n + 6);
    Matrix C = K, M = K;
    Vector x = Vector::Zero(n), v = x, a = x, load = x;

    explicit Cantilever(int kind) {
        System sys;
        sys.SetNumThreads(1);
        auto mesh = chrono_types::make_shared<ChMesh>();
        mesh->SetAutomaticGravity(false);
        sys.Add(mesh);
        std::shared_ptr<ChBeamSectionEuler> section;
        if (kind == 2) {
            auto s = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>(
                24000., 40., 75., 120., 0.35, 0.02, -0.03, -0.025, 0.01,
                3., 0.01, 0.02, 0., 0.05, -0.06);
            s->SetMainInertiasInMassReference(0.01, 0.02, 0.42);
            s->SetArtificialJyyJzzFactor(0);
            section = s;
        } else {
            auto s = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>(
                24000., 40., 75., 120., kind * 0.35, kind * 0.02, kind * -0.03,
                kind * -0.025, kind * 0.01, 3., 0.03, kind * 0.05, kind * -0.06);
            s->SetInertiaJxxPerUnitLengthInMassReference(0.03);
            section = s;
        }
        section->SetRayleighDamping(0.0005, 0.12);
        ChBuilderBeamEuler builder;
        ChVector3d tip = kind == 2 ? ChVector3d(0.5, 1, 1) : ChVector3d(1.5, 0, 0);
        builder.BuildBeam(mesh, section, 3, VNULL, tip, VECT_Y);
        builder.GetLastBeamNodes().front()->SetFixed(true);
        sys.Initialize();
        for (int i = 0; i < 3; ++i) {
            auto e = builder.GetLastBeamElements().at(i);
            e->SetDisableCorotate(true);
            e->SetUseGeometricStiffness(false);
            e->Update();
            // Chrono's angular DOFs and their conjugate moments are node-local.
            Matrix T = Matrix::Identity(12, 12);
            T.block<3, 3>(3, 3) = e->GetNodeA()->GetRotMat().transpose();
            T.block<3, 3>(9, 9) = e->GetNodeB()->GetRotMat().transpose();
            auto add = [&](Matrix& global, int k, int c, int m) {
                Matrix element(12, 12);
                e->ComputeKRMmatricesGlobal(element, k, c, m);
                global.block<12, 12>(6 * i, 6 * i) += T.transpose() * element * T;
            };
            add(K, 1, 0, 0);
            add(C, 0, 1, 0);
            add(M, 0, 0, 1);
        }
        if (!C.isApprox(0.12 * M + 0.0005 * K, 1e-12)) throw std::runtime_error("damping");
    }

    unsigned int GetNumCoordsPosLevel() override { return n; }
    unsigned int GetNumCoordsVelLevel() override { return n; }
    unsigned int GetNumCoordsAccLevel() override { return n; }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override { X = x; V = v; T = time; }
    void StateScatter(const ChState& X, const ChStateDelta& V, double T, UpdateFlags) override {
        x = X; v = V; time = T;
    }
    void StateGatherAcceleration(ChStateDelta& A) override { A = a; }
    void StateScatterAcceleration(const ChStateDelta& A) override { a = A; }
    void LoadResidual_F(Vector& R, double c) override {
        R += c * (load - K.bottomRightCorner(n, n) * x - C.bottomRightCorner(n, n) * v);
    }
    void LoadResidual_Mv(Vector& R, const Vector& w, double c) override {
        R += c * (M.bottomRightCorner(n, n) * w);
    }
    bool StateSolveCorrection(ChStateDelta& d, Vector&, const Vector& R, const Vector&,
            double ca, double cv, double cx, const ChState&, const ChStateDelta&,
            double, bool, UpdateFlags, bool, bool) override {
        Matrix A = (ca * M - cv * C - cx * K).bottomRightCorner(n, n);
        d = A.ldlt().solve(R);
        return true;
    }
    void LoadResidual_CqL(Vector&, const Vector&, double) override {}
    void LoadConstraint_C(Vector&, double, double, bool, double) override {}
    void LoadConstraint_Ct(Vector&, double, double) override {}
};

int main() {
    std::cout << std::setprecision(17);
    for (int kind : {0, 1, 2}) {
        Cantilever b(kind);
        ChTimestepperNewmark stepper(&b);
        stepper.SetGammaBeta(0.5, 0.25);
        stepper.SetAbsTolerances(1e-11);
        stepper.AcceptTerminatedStep(false);
        for (int step = 1; step <= 64; ++step) {
            b.load.tail(6) << 0.5, -1., 0.3, -0.075, 0.02, 0.08;
            b.load *= step <= 16 ? 1. : (step <= 32 ? -0.5 : 0.);
            stepper.Advance(1. / 256.);
            // Recover eliminated rows using the same Chrono tangents.
            Vector balance = b.K.rightCols(b.n) * b.x + b.C.rightCols(b.n) * b.v + b.M.rightCols(b.n) * b.a;
            if (!balance.allFinite() || (balance.tail(b.n) - b.load).norm() > 1e-10)
                throw std::runtime_error("equilibrium");
            std::cout << kind << ',' << step << ',' << b.time;
            for (auto p : {&b.load, &b.x, &b.v, &b.a})
                for (int i = b.n - 6; i < b.n; ++i) std::cout << ',' << (*p)(i);
            for (int i = 0; i < 6; ++i) std::cout << ',' << balance(i);
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$tmp/beam-transient.csv"
cp "$tmp/beam-transient.csv" "$out/"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/beam_transient.mjs" "$3" "$out/beam-transient.csv"
fi
