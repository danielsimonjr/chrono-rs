#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-measures.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# The settings_container, the measures_container and the matrix helpers of
# Chrono::Multicore after 10 steps of 0.002 s of three scenes:
#   0  ChSystemMulticoreNSC, SLIDING, APGD, 20 sliding and 10 stabilization
#      iterations: a fixed floor box, a sphere with products of inertia and
#      a box on it, a pendulum on a ChLinkLockSpherical, two shafts on a
#      ChShaftsGear and a ChParticleContainer of eight particles
#   1  ChSystemMulticoreSMC, Hertz, OneStep: the same bodies and joint
#   2  ChSystemMulticoreNSC: the pendulum alone, without collision (one
#      step, then AssembleSystem: with a contact it never returns, since the
#      loop of ChSystemMulticoreNSC.cpp:157 runs to num_rigid_contacts,
#      which AddContact increments)
# Rows (no header), after `scene,tag,step`:
#   0  the settings after the constructor: collision_envelope,
#      use_aabb_active, broadphase_grid, bins_per_axis(3), bin_size(3),
#      grid_density, narrowphase_algorithm, then tolerance, tol_speed,
#      tolerance_objective, update_rhs, test_objective, alpha,
#      contact_recovery_speed, bilateral_clamp_speed, clamp_bilaterals,
#      compute_N, use_full_inertia_tensor, the five iteration limits
#      (max_iteration, normal, sliding, spinning, bilateral), solver_type,
#      solver_mode, local_solver_mode, contact_force_model,
#      adhesion_force_model, tangential_displ_mode,
#      use_material_properties, characteristic_vel, min_slip_vel,
#      min_roll_vel, min_spin_vel, cache_step_length, precondition,
#      use_power_iteration, max_power_iteration, power_iter_tolerance,
#      skip_residual, step_size (enumerators as integers)
#   1  step_size, gravity(3), tol_speed, local_solver_mode after a step
#   2  collision_measures: min_bounding_point, max_bounding_point,
#      global_origin, bin_size, inv_bin_size (3 each), bins active, bin
#      intersections, possible contacts, rigid bounding points (3 each),
#      part_bins_per_axis, part bounding points (3 each)
#   3  solver_measures: total_iteration, residual, objective_value,
#      old_objective_value, the bilateral, normal, sliding and spinning step
#      lengths, lambda_max, GetResidual(), the history length n, then n
#      values of maxd_hist and n of maxdeltalambda_hist
#   4  M of ComputeMassMatrix, (row, column, value) in storage order
#   5  ChConstraintRigidRigid::Dx of the contact impulses (6 per body),
#      then D_Tx of the velocities (3 per contact)
#   6  ct_body_map (scene 1), one entry per body
#   7  SolveSystem after the last step: gamma, then the velocities (the
#      bodies and the time stay): the count of gamma first
#   8  AssembleSystem (scene 2): 13 values per constraint (Cq_a, Cq_b,
#      right-hand side), then the speeds (6 per body) and forces (6 per
#      body) of the variables
#   10 GetBodyAppliedForce and GetBodyAppliedTorque of every body
#   11 CalculateConstraintViolation: the largest, then one per constraint
#   12 GetNumBodies, GetNumShafts, GetNumContacts, GetNumConstraints,
#      GetNumConstraintsBilateral, GetNumConstraintsUnilateral
#   13 the measures that no C++ code fills: tet_bins_per_axis and the tet
#      bounding points (3 each), then the lengths of time, apgd_beta,
#      apgd_step, apgd_step_time and violation
#   9  13 values per body (position, rotation wxyz, linear velocity,
#      angular velocity in the body frame)
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
module=${CHRONO_MULTICORE_BUILD:-$build/lib}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_multicore/constraints/ChConstraintRigidRigid.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);
static std::ofstream out;

static void put(const real3& v) {
    out << ',' << v.x << ',' << v.y << ',' << v.z;
}
static void put(const vec3& v) {
    out << ',' << v.x << ',' << v.y << ',' << v.z;
}

static void settings(int scene, settings_container& s) {
    out << scene << ",0,0," << s.collision.collision_envelope << ',' << s.collision.use_aabb_active << ',' << (int)s.collision.broadphase_grid;
    put(s.collision.bins_per_axis);
    put(s.collision.bin_size);
    out << ',' << s.collision.grid_density << ',' << (int)s.collision.narrowphase_algorithm;
    const auto& c = s.solver;
    out << ',' << c.tolerance << ',' << c.tol_speed << ',' << c.tolerance_objective << ',' << c.update_rhs << ',' << c.test_objective << ',' << c.alpha << ','
        << c.contact_recovery_speed << ',' << c.bilateral_clamp_speed << ',' << c.clamp_bilaterals << ',' << c.compute_N << ',' << c.use_full_inertia_tensor << ','
        << c.max_iteration << ',' << c.max_iteration_normal << ',' << c.max_iteration_sliding << ',' << c.max_iteration_spinning << ',' << c.max_iteration_bilateral
        << ',' << (int)c.solver_type << ',' << (int)c.solver_mode << ',' << (int)c.local_solver_mode << ',' << (int)c.contact_force_model << ','
        << (int)c.adhesion_force_model << ',' << (int)c.tangential_displ_mode << ',' << c.use_material_properties << ',' << c.characteristic_vel << ','
        << c.min_slip_vel << ',' << c.min_roll_vel << ',' << c.min_spin_vel << ',' << c.cache_step_length << ',' << c.precondition << ',' << c.use_power_iteration
        << ',' << c.max_power_iteration << ',' << c.power_iter_tolerance << ',' << c.skip_residual << ',' << s.step_size << '\n';
}

static void state(int scene, int step, ChSystemMulticore& sys) {
    out << scene << ",9," << step;
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChVector3d v = b->GetPosDt();
        const ChVector3d w = b->GetAngVelLocal();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ','
            << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z();
    }
    out << '\n';
}

static void rows(int scene, int step, ChSystemMulticore& sys) {
    auto* dm = sys.data_manager;
    const auto& s = *sys.GetSettings();
    out << scene << ",1," << step << ',' << s.step_size;
    put(s.gravity);
    out << ',' << s.solver.tol_speed << ',' << (int)s.solver.local_solver_mode << '\n';
    const auto& c = dm->measures.collision;
    out << scene << ",2," << step;
    put(c.min_bounding_point);
    put(c.max_bounding_point);
    put(c.global_origin);
    put(c.bin_size);
    put(c.inv_bin_size);
    out << ',' << c.number_of_bins_active << ',' << c.number_of_bin_intersections << ',' << c.number_of_contacts_possible;
    put(c.rigid_min_bounding_point);
    put(c.rigid_max_bounding_point);
    if (scene == 0) {
        put(c.part_bins_per_axis);
        put(c.part_min_bounding_point);
        put(c.part_max_bounding_point);
    }
    out << '\n';
    const auto& m = dm->measures.solver;
    auto solver = std::static_pointer_cast<ChIterativeSolverMulticore>(sys.GetSolver());
    out << scene << ",3," << step << ',' << m.total_iteration << ',' << m.residual << ',' << m.objective_value << ',' << m.old_objective_value << ','
        << m.bilateral_apgd_step_length << ',' << m.normal_apgd_step_length << ',' << m.sliding_apgd_step_length << ',' << m.spinning_apgd_step_length << ','
        << m.lambda_max << ',' << solver->GetResidual() << ',' << m.maxd_hist.size();
    for (real v : m.maxd_hist)
        out << ',' << v;
    for (real v : m.maxdeltalambda_hist)
        out << ',' << v;
    out << '\n';
    out << scene << ",13," << step;
    put(c.tet_bins_per_axis);
    put(c.tet_min_bounding_point);
    put(c.tet_max_bounding_point);
    for (const auto* list : {&m.time, &m.apgd_beta, &m.apgd_step, &m.apgd_step_time, &m.violation})
        out << ',' << list->size();
    out << '\n';
    solver->ComputeMassMatrix();
    out << scene << ",4," << step;
    const auto& M = dm->host_data.M;
    for (int r = 0; r < M.outerSize(); ++r)
        for (SparseMatrixType::InnerIterator it(M, r); it; ++it)
            out << ',' << it.row() << ',' << it.col() << ',' << it.value();
    out << '\n';
    if (scene == 0) {
        const uint nc = dm->cd_data->num_rigid_contacts;
        VectorType x = VectorType::Zero(dm->num_rigid_bodies * 6);
        dm->rigid_rigid->Dx(dm->host_data.gamma, x);
        VectorType y = VectorType::Zero(3 * nc);
        dm->rigid_rigid->D_Tx(dm->host_data.v, y);
        out << scene << ",5," << step;
        for (int i = 0; i < x.size(); ++i)
            out << ',' << x[i];
        for (int i = 0; i < y.size(); ++i)
            out << ',' << y[i];
        out << '\n';
    } else if (scene == 1) {
        out << scene << ",6," << step;
        for (int i : dm->host_data.ct_body_map)
            out << ',' << i;
        out << '\n';
    }
    out << scene << ",10," << step;
    for (auto& b : sys.GetBodies())
        for (const ChVector3d& f : {sys.GetBodyAppliedForce(b.get()), sys.GetBodyAppliedTorque(b.get())})
            out << ',' << f.x() << ',' << f.y() << ',' << f.z();
    out << '\n';
    std::vector<double> violation;
    const double largest = sys.CalculateConstraintViolation(violation);
    out << scene << ",11," << step << ',' << largest;
    for (double v : violation)
        out << ',' << v;
    out << '\n';
    out << scene << ",12," << step << ',' << sys.GetNumBodies() << ',' << sys.GetNumShafts() << ',' << sys.GetNumContacts() << ',' << sys.GetNumConstraints()
        << ',' << sys.GetNumConstraintsBilateral() << ',' << sys.GetNumConstraintsUnilateral() << '\n';
    state(scene, step, sys);
}

template <class M>
static std::shared_ptr<ChBody> body(ChSystemMulticore& sys, double mass, ChVector3d inertia, ChVector3d products, ChVector3d pos, M mat) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetInertiaXX(inertia);
    b->SetInertiaXY(products);
    b->SetPos(pos);
    b->EnableCollision(mat != nullptr);
    return b;
}

template <class M>
static void build(ChSystemMulticore& sys, int scene, std::shared_ptr<M> mat) {
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    std::shared_ptr<M> none;
    auto ground = body(sys, 1, {1, 1, 1}, {0, 0, 0}, {0, 0, 0}, scene == 2 ? none : mat);
    ground->SetFixed(true);
    if (scene != 2)
        utils::AddBoxGeometry(ground.get(), mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(ground);
    if (scene != 2) {
        auto ball = body(sys, 0.4, {0.004, 0.005, 0.006}, {0.0005, -0.00025, 0.001}, {1, 0.25, 0.1496}, mat);
        ball->SetPosDt({0.25, -0.125, 0});
        ball->SetAngVelParent({1, -2, 0.5});
        utils::AddSphereGeometry(ball.get(), mat, 0.15);
        sys.AddBody(ball);
        auto box = body(sys, 0.5, {0.01, 0.0125, 0.015}, {0, 0, 0}, {0.25, -1, 0.1246}, mat);
        box->SetPosDt({0, 0.5, 0});
        utils::AddBoxGeometry(box.get(), mat, ChVector3d(0.5, 0.375, 0.25));
        sys.AddBody(box);
    }
    auto bob = body(sys, 0.7, {0.01, 0.02, 0.03}, {0, 0, 0}, {-1, 0, 1}, none);
    bob->SetAngVelParent({0, 0.5, 0.25});
    sys.AddBody(bob);
    auto joint = chrono_types::make_shared<ChLinkLockSpherical>();
    joint->Initialize(bob, ground, ChFrame<>(ChVector3d(-1.5, 0, 1)));
    sys.AddLink(joint);
}

int main(int argc, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    const double dt = 0.002;
    {
        ChSystemMulticoreNSC sys;
        settings(0, *sys.GetSettings());
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.bins_per_axis = vec3(8, 6, 4);
        cfg.solver.max_iteration_sliding = 20;
        cfg.solver.max_iteration_bilateral = 10;
        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(0.4f);
        build(sys, 0, mat);
        std::shared_ptr<ChShaft> shafts[2];
        for (int i = 0; i < 2; ++i) {
            shafts[i] = chrono_types::make_shared<ChShaft>();
            shafts[i]->SetInertia(i ? 1.2 : 0.5);
            shafts[i]->SetAppliedLoad(i ? 0 : 1.5);
            sys.AddShaft(shafts[i]);
        }
        auto gear = chrono_types::make_shared<ChShaftsGear>();
        gear->Initialize(shafts[0], shafts[1]);
        gear->SetTransmissionRatio(-2);
        sys.Add(gear);
        auto particles = chrono_types::make_shared<ChParticleContainer>();
        sys.Add3DOFContainer(particles);
        particles->kernel_radius = 0.1;
        particles->collision_envelope = 0.001;
        particles->mass = 0.05;
        std::vector<real3> pos, vel;
        for (int i = 0; i < 8; ++i) {
            pos.push_back(real3(-0.5 + 0.09375 * (i % 2), 0.09375 * (i / 2 % 2), 0.0625 + 0.09375 * (i / 4)));
            vel.push_back(real3(0, 0, 0));
        }
        particles->AddBodies(pos, vel);
        for (int k = 1; k <= 10; ++k) {
            sys.DoStepDynamics(dt);
            rows(0, k, sys);
        }
        sys.SolveSystem();
        auto* dm = sys.data_manager;
        out << "0,7,10," << dm->host_data.gamma.size();
        for (int i = 0; i < dm->host_data.gamma.size(); ++i)
            out << ',' << dm->host_data.gamma[i];
        for (int i = 0; i < dm->host_data.v.size(); ++i)
            out << ',' << dm->host_data.v[i];
        out << '\n';
        state(0, 10, sys);
    }
    {
        ChSystemMulticoreSMC sys;
        settings(1, *sys.GetSettings());
        auto& cfg = *sys.GetSettings();
        cfg.collision.bins_per_axis = vec3(8, 6, 4);
        cfg.solver.max_iteration_bilateral = 10;
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        mat->SetYoungModulus(1e6f);
        mat->SetFriction(0.4f);
        build(sys, 1, mat);
        for (int k = 1; k <= 10; ++k) {
            sys.DoStepDynamics(dt);
            rows(1, k, sys);
        }
    }
    {
        ChSystemMulticoreNSC sys;
        build(sys, 2, chrono_types::make_shared<ChContactMaterialNSC>());
        sys.GetSettings()->solver.max_iteration_bilateral = 10;
        sys.DoStepDynamics(dt);
        state(2, 1, sys);
        sys.AssembleSystem();
        out << "2,8,1";
        auto descriptor = sys.GetSystemDescriptor();
        for (auto* c : descriptor->GetConstraints()) {
            auto* two = dynamic_cast<ChConstraintTwoBodies*>(c);
            for (int i = 0; i < 6; ++i)
                out << ',' << two->Get_Cq_a()(i);
            for (int i = 0; i < 6; ++i)
                out << ',' << two->Get_Cq_b()(i);
            out << ',' << two->GetRightHandSide();
        }
        for (auto& b : sys.GetBodies())
            for (int i = 0; i < 6; ++i)
                out << ',' << b->Variables().State()(i);
        for (auto& b : sys.GetBodies())
            for (int i = 0; i < 6; ++i)
                out << ',' << b->Variables().Force()(i);
        out << '\n';
        state(2, 1, sys);
    }
    out.close();
    return out ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-measures.csv" >/dev/null
