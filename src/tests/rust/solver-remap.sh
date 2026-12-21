#!/usr/bin/env bash
# Usage: bash solver-remap.sh BUILD OUT [--history]
set -euo pipefail
case "${3:-}" in
    "") recorded=false ;;
    --history) recorded=true ;;
    *) echo "Expected --history" >&2; exit 1 ;;
esac
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# One real descriptor per time step: mode, step, contact mask, nv, nc,
# friction, lock penalty, limit, inverse mass diagonal, free velocities,
# rows (key, RHS, compliance, Jacobian), seed, residuals, velocity, impulse.
# --history appends solver settings, both iteration histories and descriptor
# diagnostics, including a separate unilateral probe after every solve.
cat > "$tmp/remap.cpp" <<'CPP'
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/collision/bullet/BulletCollision/CollisionDispatch/cbtCollisionWorld.h"
#include "chrono/collision/bullet/BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include <array>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;

void emit(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v[i];
}

// ChSolverADMM takes warm values from the caller. Carry a joint's three
// scalars and the impulse on each sphere in world space between steps.
class Capture : public ChSolverADMM {
  public:
    explicit Capture(int mode) : mode(mode) {
        SetAcceleration(mode ? NESTEROV : BASIC);
        SetDiagonalPreconditioner(true);
        SetRhoBilaterals(.025);
        SetMaxIterations(6);
        SetTolerancePrimal(0);
        SetToleranceDual(0);
        if (RECORD_ADMM) {
            SetMaxIterations(16);
            SetRecordViolation(true);
            SetRho(.17);
            SetSigma(.0002);
            SetTolerancePrimal(1e-6);
            SetToleranceDual(2e-6);
        }
    }
    int mask = 0;
    int tick = 0;
    std::array<ChBody*,2> spheres;
    double Solve(ChSystemDescriptor& d) override {
        int n = d.CountActiveVariables(), m = d.CountActiveConstraints();
        if (n != 12 || (m != 3 && m != 6 && m != 9))
            throw std::runtime_error("Unexpected descriptor size at step " + std::to_string(tick) +
                                     " (" + std::to_string(n) + "," + std::to_string(m) + ")");
        for (int i = 0; i < 2; ++i)
            if (spheres[i]->Variables().GetOffset() != 6*i)
                throw std::runtime_error("Changed body order");
        ChSparseMatrix J(m,n);
        d.PasteConstraintsJacobianMatrixInto(J);
        ChVectorDynamic<> inv, free, b(m);
        for (auto* v : d.GetVariables()) {
            if (v->IsActive()) {
                ChVectorDynamic<> unit = ChVectorDynamic<>::Ones(v->GetDOF());
                v->ComputeMassInverseTimesVector(v->State(), unit);
            }
        }
        d.FromVariablesToVector(inv);
        d.SchurComplementUpdateConstraints(true);
        d.SchurComplementRHS(b, &free);
        std::cout << mode << ',' << tick << ',' << mask << ',' << n << ',' << m
                  << ',' << double(.4f) << ',' << GetRhoBilaterals() << ',' << GetMaxIterations();
        emit(inv);
        emit(free);

        ChVectorDynamic<> seed = ChVectorDynamic<>::Zero(m);
        if (tick)
            seed.head(3) = locks;
        std::array<int, 2> offsets = {-1,-1};
        std::array<Eigen::Matrix3d, 2> axes;
        int detected = 0;
        for (int i = 0; i < m; ++i) {
            auto* c = d.GetConstraints().at(i);
            if (!c->IsActive() || c->GetMode() != (i < 3 ? ChConstraint::Mode::LOCK : ChConstraint::Mode::FRICTION))
                throw std::runtime_error("Unexpected constraint order");
            int key = 100 + i;
            if (i >= 3) {
                // Each contact involves one dynamic sphere and one fixed
                // pad. Its translational Jacobian gives the actual N/U/V
                // directions for the impulse applied to the dynamic body.
                int body = J.block(i,0,1,3).squaredNorm() > .5 ? 0 : 1;
                int axis = (i-3) % 3;
                if (axis == 0) {
                    if (offsets[body] >= 0)
                        throw std::runtime_error("Duplicate contact key");
                    offsets[body] = i;
                    detected |= 1 << body;
                }
                if (offsets[body] + axis != i)
                    throw std::runtime_error("Contact triple split across bodies");
                key = (body+1)*10 + axis;
                for (int k = 0; k < 3; ++k)
                    axes[body](axis,k) = J.coeff(i,6*body+k);
                if (active & (1 << body))
                    seed[i] = axes[body].row(axis).dot(world[body]);
            }
            std::cout << ',' << key << ',' << c->GetRightHandSide() << ',' << c->GetComplianceTerm();
            for (int j = 0; j < n; ++j)
                std::cout << ',' << J.coeff(i,j);
        }
        if (detected != mask)
            throw std::runtime_error("Unexpected sphere-pad contact set at step " + std::to_string(tick) + " detected " + std::to_string(detected));
        emit(seed);
        EnableWarmStart(tick != 0);
        if (tick) {
            d.FromVectorToVariables(velocity);
            d.FromVectorToConstraints(seed);
        }
        if (RECORD_ADMM) {
            // NESTEROV retains old unused history entries across solves.
            // Start with fresh buffers while keeping the descriptor warm.
            int limit = GetMaxIterations();
            SetMaxIterations(0);
            SetMaxIterations(limit);
        }
        double result = ChSolverADMM::Solve(d);
        ChVectorDynamic<> lambda;
        d.FromVariablesToVector(velocity);
        d.FromConstraintsToVector(lambda);
        std::cout << ',' << GetErrorPrimal() << ',' << GetErrorDual();
        emit(velocity);
        emit(lambda);
        if (RECORD_ADMM) {
            auto& violation = GetViolationHistory();
            auto& change = GetDeltalambdaHistory();
            int count = GetMaxIterations();
            while (count && violation[count-1] == 0 && change[count-1] == 0)
                --count;
            std::cout << ',' << GetRho() << ',' << GetSigma() << ',' << GetTolerancePrimal()
                      << ',' << GetToleranceDual() << ',' << count << ',' << GetError();
            for (double x : violation)
                std::cout << ',' << x;
            for (double x : change)
                std::cout << ',' << x;
            auto diagnostics = [&] {
                double maximum, feasibility;
                d.ComputeFeasibilityViolation(maximum, feasibility);
                std::cout << ',' << maximum << ',' << feasibility;
                for (auto* c : d.GetConstraints())
                    std::cout << ',' << c->GetResidual();
            };
            diagnostics();
            // Exercise scalar complementarity separately without changing
            // any data that the next dynamics step will see.
            auto* probe = d.GetConstraints()[0];
            double rhs = probe->GetRightHandSide();
            probe->SetMode(ChConstraint::Mode::UNILATERAL);
            probe->SetRightHandSide(tick % 2 ? .75 : -.75);
            probe->SetLagrangeMultiplier(.375);
            diagnostics();
            probe->SetMode(ChConstraint::Mode::LOCK);
            probe->SetRightHandSide(rhs);
            probe->SetLagrangeMultiplier(lambda[0]);
            probe->ComputeResidual();
        }
        std::cout << '\n';
        locks = lambda.head(3);
        active = detected;
        for (int body = 0; body < 2; ++body)
            if (offsets[body] >= 0)
                world[body] = axes[body].transpose() * lambda.segment<3>(offsets[body]);
        ++tick;
        return result;
    }

  private:
    int mode;
    int active = 0;
    ChVectorDynamic<> velocity;
    Eigen::Vector3d locks;
    std::array<Eigen::Vector3d, 2> world;
};

int main() {
    std::cout << std::setprecision(17);
    for (int mode : {0,1}) {
        ChSystemNSC sys;
        sys.SetNumThreads(1,1,1);
        sys.SetGravityY();
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto solver = std::make_shared<Capture>(mode);
        auto mat = std::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(.4f);
        mat->SetRestitution(0);
        std::array<std::shared_ptr<ChBody>,2> balls, pads;
        for (int i = 0; i < 2; ++i) {
            balls[i] = std::make_shared<ChBodyEasySphere>(.15, i ? 190. : 130., false, true, mat);
            balls[i]->SetPos({i ? .4 : -.4, .2, 0.});
            balls[i]->SetPosDt({i ? -.18 : .26, -.6, i ? .12 : -.06});
            sys.Add(balls[i]);
            solver->spheres[i] = balls[i].get();
        }
        for (auto& pad : pads) {
            pad = std::make_shared<ChBodyEasyBox>(.6,.2,.6,1000.,false,true,mat);
            pad->SetFixed(true);
            sys.Add(pad);
        }
        auto joint = std::make_shared<ChLinkMateGeneric>(true,true,true,false,false,false);
        joint->Initialize(balls[0], balls[1], ChFramed({.01,.3,.04}, QUNIT));
        sys.Add(joint);
        sys.SetSolver(solver);
        for (int mask : {0,1,3,3,2,3,1,0,2,3,0}) {
            solver->mask = mask;
            // The supports teleport between samples. Discard obsolete
            // Bullet witnesses before detecting each new contact set.
            auto collision = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
            auto dispatcher = collision->GetBulletCollisionWorld()->getDispatcher();
            for (int k = 0; k < dispatcher->getNumManifolds(); ++k)
                dispatcher->getManifoldByIndexInternal(k)->clearManifold();
            for (int i = 0; i < 2; ++i) {
                double angle = .025 * ((solver->tick + 2*i) % 5 - 2);
                auto rotation = QuatFromAngleZ(angle) * QuatFromAngleX(.013 * (i+1));
                auto normal = rotation.Rotate(VECT_Y);
                double separation = (mask & (1 << i)) ? .249 : .45;
                pads[i]->SetRot(rotation);
                pads[i]->SetPos(balls[i]->GetPos() - normal * separation);
            }
            sys.DoStepDynamics(.003);
        }
        if (solver->tick != 11)
            throw std::runtime_error("Expected one ADMM solve per dynamics step");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DRECORD_ADMM="$recorded" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/remap.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/remap"
"$tmp/remap" > "$out/cpp.csv"
