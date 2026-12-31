#!/usr/bin/env bash
# bash core-hydrodynamics.sh BUILD OUT [--legacy]
# For --legacy use ChLoadHydrodynamics.cpp from before #835 (for example c119d7e94).
# ChLoadHydrodynamics: its hooks at one state and steps of a ChSystemNSC with the Euler implicit linearized stepper.
# Headerless cpp.csv, rows of scene, hook, values.
#   0 the setup: the number of bodies; for each the mass, the principal moments, the position and rotation of the COM
#     frame, the velocity, the angular velocity in body axes, the REF frame in the COM frame (position, rotation) and
#     whether it is fixed; the number of hydrodynamic bodies, their indices in the order of the load, 1 for the axes of
#     the body and 0 for the inertial ones, and the 6 x 6n blocks
#   1 IntLoadResidual_F with factor 0.7 on R_i = 0.05 i; 2 IntLoadResidual_Mv with factor 0.3 on zeros for
#     w_i = 0.1 i - 0.4; 3 the KRM matrix of LoadKRMMatrices(5, 7, 1.3), in the order of the load
#   10 + k the bodies after step 5 (k + 1): position, rotation, velocity, angular velocity in body axes
#   4 the blocks set before step 31 with the axes, as in the setup
# Scenes 0 to 3: two free ChBody and a ChBodyAuxRef with a turned COM frame, all in another order in the load, beside a
#   body out of the fluid, for each of the axes, then with the first body of the load fixed. The residuals skip the
#   fixed body. The legacy build adds its rows to the first free body.
# Scenes 10 to 15: 60 steps of 5 ms of the bodies of scenes 0 and 1 under gravity with ChSolverSparseLU, ChSolverBB and
#   ChSolverAPGD, which take the mass inverse. SetBodyAddedMassBlocks, UpdateBodyAddedMassBlocks and SetAddedMassFrame
#   change the load before step 31.
# Scenes 20 and 21: 4 steps of scenes 2 and 3 with ChSolverSparseLU, a row 10 + k after each. The dry body falls freely
#   except in the legacy replay, where it incorrectly receives momentum from the fixed participant.
#   Scene 22: scene 10 with a ChLinkLockRevolute
#   between the first two bodies at a point 0.4 m along x from the first body, about its z axis.
# Scenes 30 and 31: a fixed floor z = 0 and two balls of radius 0.25 m in the fluid, the second out of reach of the floor,
#   40 steps with ChSolverBB and ChSolverAPGD (200 iterations) and an NSC contact with friction 0.3 while the gap of the
#   first ball is below 0.01 m. The change of the blocks before step 31 also leads to the axes of the bodies.
#   ChSolverBB runs without its preconditioner: with the inverse of the full mass matrix, ChSystemDescriptor.cpp:540-543
#   gives each row of a contact its own factor (the code for the masses of the bodies, :577, gives one to the three), so the
#   projection on the friction cone is not that of the metric and the solver stops short of the solution (the normal speed
#   after step 8 of scene 30 is -0.588 m/s, not -0.562 m/s, after 200 as after 20000 iterations).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-hydrodynamics.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include <vector>

#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLoadHydrodynamics.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

class Probe : public ChLoadHydrodynamics {
  public:
    using ChLoadHydrodynamics::ChLoadHydrodynamics;
    ChMatrixDynamic<> Krm() { return m_KRM.GetMatrix(); }
};

using Values = std::vector<double>;
void Add(Values& v, const ChVector3d& a) { v.insert(v.end(), {a.x(), a.y(), a.z()}); }
void Add(Values& v, const ChQuaterniond& q) { v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3()}); }
void Add(Values& v, const ChMatrixDynamic<>& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++)
            v.push_back(m(i, j));
}
void Row(int scene, int hook, const Values& v) {
    std::printf("%d,%d", scene, hook);
    for (double x : v)
        std::printf(",%.17g", x == 0 ? 0. : x);
    std::printf("\n");
}

// The coefficients of n bodies: a symmetric matrix with every coupling.
std::vector<ChMatrixDynamic<>> Blocks(int n, double scale) {
    ChMatrixDynamic<> a(6 * n, 6 * n);
    for (int i = 0; i < 6 * n; i++)
        for (int j = 0; j < 6 * n; j++) {
            int lo = std::min(i, j), hi = std::max(i, j);
            a(i, j) = scale * (i == j ? 2 + 0.3 * (i % 7) : 0.25 / (1 + hi - lo) * ((lo + 2 * hi) % 3 - 1));
        }
    std::vector<ChMatrixDynamic<>> out;
    for (int i = 0; i < n; i++)
        out.push_back(a.middleRows(6 * i, 6));
    return out;
}

// The row of the setup.
void Setup(int id, const std::vector<std::shared_ptr<ChBody>>& bodies, const std::vector<int>& order, bool body_axes,
           const std::vector<ChMatrixDynamic<>>& blocks) {
    Values v{(double)bodies.size()};
    for (auto& b : bodies) {
        v.push_back(b->GetMass());
        Add(v, b->GetInertiaXX());
        Add(v, b->GetPos());
        Add(v, b->GetRot());
        Add(v, b->GetPosDt());
        Add(v, b->GetAngVelLocal());
        ChFrame<> ref = static_cast<const ChFrame<>&>(*b).GetInverse() * static_cast<const ChFrame<>&>(b->GetFrameRefToAbs());
        Add(v, ref.GetPos());
        Add(v, ref.GetRot());
        v.push_back(b->IsFixed());
    }
    v.push_back((double)order.size());
    for (int k : order)
        v.push_back(k);
    v.push_back(body_axes);
    for (auto& b : blocks)
        Add(v, b);
    Row(id, 0, v);
}

void State(int id, int hook, const std::vector<std::shared_ptr<ChBody>>& bodies) {
    Values v;
    for (auto& b : bodies) {
        Add(v, b->GetPos());
        Add(v, b->GetRot());
        Add(v, b->GetPosDt());
        Add(v, b->GetAngVelLocal());
    }
    Row(id, hook, v);
}

struct Scene {
    ChSystemNSC sys;
    std::vector<std::shared_ptr<ChBody>> bodies;
    std::vector<int> order{3, 1, 2};
    std::shared_ptr<Probe> load;

    Scene(int id, bool body_axes, bool fixed) {
        sys.SetGravitationalAcceleration({0.3, -0.2, -9.81});
        for (int i = 0; i < 4; i++) {
            std::shared_ptr<ChBody> b;
            ChFrame<> com({0.8 * i, 0.3 - 0.2 * i, 0.1 * i * i}, ChQuaterniond(1, 0.2 * i, -0.3, 0.1 * i).GetNormalized());
            if (i == 2) {
                auto aux = chrono_types::make_shared<ChBodyAuxRef>();
                ChFrame<> com_to_ref({0.15, -0.1, 0.25}, ChQuaterniond(0.9, 0.1, 0.3, -0.2).GetNormalized());
                aux->SetFrameCOMToRef(com_to_ref);
                aux->SetFrameRefToAbs(com * com_to_ref.GetInverse());
                b = aux;
            } else {
                b = chrono_types::make_shared<ChBody>();
                b->SetPos(com.GetPos());
                b->SetRot(com.GetRot());
            }
            b->SetMass(1.5 + 0.5 * i);
            b->SetInertiaXX({0.4 + 0.1 * i, 0.5, 0.7 - 0.05 * i});
            b->SetPosDt({0.2 * i, -0.1, 0.3 - 0.1 * i});
            b->SetAngVelLocal({0.5 - 0.3 * i, 1.1, 0.4 * i});
            b->SetFixed(fixed && i == 3);
            sys.AddBody(b);
            bodies.push_back(b);
        }
        // A fixed body is the first of the load and the last of the system.
        auto blocks = Blocks(3, 1);
        ChBodyAddedMassBlocks set;
        for (int k = 0; k < 3; k++)
            set.push_back({bodies[order[k]], blocks[k]});
        load = chrono_types::make_shared<Probe>(set);
        if (load->GetAddedMassFrame() != ChLoadHydrodynamics::AddedMassFrame::INERTIAL)
            std::exit(1);
        if (body_axes)
            load->SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame::BODY);
        sys.Add(load);

        Setup(id, bodies, order, body_axes, blocks);
    }

    void Hooks(int id) {
        sys.Setup();
        sys.Update(0, UpdateFlags::UPDATE_ALL);
        int n = sys.GetNumCoordsVelLevel();
        ChVectorDynamic<> r(n), w(n);
        for (int i = 0; i < n; i++) {
            r(i) = 0.05 * i;
            w(i) = 0.1 * i - 0.4;
        }
        load->IntLoadResidual_F(0, r, 0.7);
        Row(id, 1, Values(r.data(), r.data() + n));
        r.setZero();
        load->IntLoadResidual_Mv(0, r, w, 0.3);
        Row(id, 2, Values(r.data(), r.data() + n));
        load->LoadKRMMatrices(5, 7, 1.3);
        Values k;
        Add(k, load->Krm());
        Row(id, 3, k);
    }

    void Steps(int id, bool body_axes, int last = 60, int every = 5) {
        for (int step = 1; step <= last; step++) {
            if (step == 31) {
                // The whole matrix, then larger blocks of the bodies alone, in the other axes.
                auto blocks = Blocks(3, 0.6);
                load->SetBodyAddedMassBlocks(blocks);
                std::vector<ChMatrix66d> own;
                for (int k = 0; k < 3; k++) {
                    ChMatrix66d m = 1.5 * blocks[k].block(0, 6 * k, 6, 6);
                    blocks[k].block(0, 6 * k, 6, 6) = m;
                    own.push_back(m);
                }
                load->UpdateBodyAddedMassBlocks(own);
                using Frame = ChLoadHydrodynamics::AddedMassFrame;
                load->SetAddedMassFrame(body_axes ? Frame::INERTIAL : Frame::BODY);
                Values v{body_axes ? 0. : 1.};
                for (auto& b : blocks)
                    Add(v, b);
                Row(id, 4, v);
            }
            sys.DoStepDynamics(5e-3);
            if (step % every == 0) {
                State(id, 9 + step / every, bodies);
            }
        }
    }
};

struct Floor : ChSystem::CustomCollisionCallback {
    std::vector<std::shared_ptr<ChBody>> bodies;
    std::shared_ptr<ChContactMaterial> material;
    void OnCustomCollision(ChSystem* sys) override {
        const auto p = bodies[1]->GetPos();
        const double gap = p.z() - 0.25;
        if (gap > 0.01)
            return;
        ChCollisionInfo c;
        c.modelA = bodies[0]->GetCollisionModel().get();
        c.modelB = bodies[1]->GetCollisionModel().get();
        c.shapeA = c.shapeB = nullptr;
        c.vN = {0, 0, 1};
        c.vpA = {p.x(), p.y(), 0};
        c.vpB = {p.x(), p.y(), gap};
        c.distance = gap;
        c.eff_radius = 0.25;
        sys->GetContactContainer()->AddContact(c, material, material);
    }
};

void Contact(int id, ChSolver::Type type) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration({0.3, -0.2, -9.81});
    sys.SetSolverType(type);
    sys.GetSolver()->AsIterative()->SetMaxIterations(200);
    sys.GetSolver()->AsIterative()->EnableDiagonalPreconditioner(false);
    sys.SetMinBounceSpeed(0.15);
    auto floor = chrono_types::make_shared<Floor>();
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0.3f);
    floor->material = material;
    for (int i = 0; i < 3; i++) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(1.5);
        b->SetInertiaXX({0.04, 0.05, 0.06});
        b->SetPos({3. * (i == 2), 0, i == 0 ? 0 : i == 1 ? 0.27 : 9});
        b->SetPosDt({i == 1 ? 1. : 0., 0, i == 0 ? 0. : -0.3});
        b->SetAngVelLocal({0, i == 1 ? 2. : 0., 0});
        b->SetFixed(i == 0);
        b->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(material, 0.25));
        sys.AddBody(b);
        floor->bodies.push_back(b);
    }
    auto blocks = Blocks(2, 0.1);
    auto load = chrono_types::make_shared<Probe>(
        ChBodyAddedMassBlocks{{floor->bodies[2], blocks[0]}, {floor->bodies[1], blocks[1]}});
    sys.Add(load);
    sys.RegisterCustomCollisionCallback(floor);
    Setup(id, floor->bodies, {2, 1}, false, blocks);
    for (int step = 1; step <= 40; step++) {
        if (step == 31) {
            load->SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame::BODY);
            Values v{1};
            for (auto& b : blocks)
                Add(v, b);
            Row(id, 4, v);
        }
        sys.DoStepDynamics(5e-3);
        if (step % 5 == 0)
            State(id, 9 + step / 5, floor->bodies);
    }
}

int main() {
    for (int id = 0; id < 4; id++) {
        Scene s(id, id % 2 == 1, id >= 2);
        s.Hooks(id);
    }
    auto lu = [](Scene& s) { s.sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>()); };
    for (int id = 10; id < 16; id++) {
        bool body_axes = id % 2 == 1;
        Scene s(id, body_axes, false);
        if (id < 12)
            lu(s);
        else
            s.sys.SetSolverType(id < 14 ? ChSolver::Type::BARZILAIBORWEIN : ChSolver::Type::APGD);
        s.Steps(id, body_axes);
    }
    for (int id = 20; id < 22; id++) {
        Scene s(id, id == 21, true);
        lu(s);
        s.Steps(id, id == 21, 4, 1);
    }
    Scene s(22, false, false);
    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    ChFrame<> at = static_cast<const ChFrame<>&>(*s.bodies[0]) * ChFrame<>(ChVector3d(0.4, 0, 0), QUNIT);
    joint->Initialize(s.bodies[0], s.bodies[1], at);
    s.sys.AddLink(joint);
    lu(s);
    s.Steps(22, false);
    Contact(30, ChSolver::Type::BARZILAIBORWEIN);
    Contact(31, ChSolver::Type::APGD);
}
CPP
"${CXX:-$compiler}" -std=c++20 -O2 -DNDEBUG -I"$build" -I"$root/src" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case "${3:-}" in
    "") "$tmp/reference" > "$out/cpp.csv" ;;
    --legacy) "$tmp/reference" | awk -F, '/^(2|3|20|21),/ {print; count++} END {if (count != 18) exit 1}' > "$out/core-hydrodynamics-legacy.csv" ;;
    *) echo "Expected --legacy or no third argument" >&2; exit 1 ;;
esac
