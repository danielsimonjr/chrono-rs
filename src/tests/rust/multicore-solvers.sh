#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-solvers.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# One compiled ChSystemMulticoreNSC step builds the Schur problem of a
# scene with spheres, a box and a fixed ground in the NORMAL, SLIDING and
# SPINNING layouts. The table holds that problem (D^T and M^-1 D in Eigen
# storage order, E, R, friction and cohesion) and the result of every
# ChSolverMulticore* after 1, 10 and 100 iterations from gamma = 0, with the
# residual history of the longest run.
#
# Rows (first column is the tag):
#   0,p,mode,contacts,dof,constraints,tol_speed (step * tolerance, set by the step)
#   1,p,i,sliding,rolling,spinning,cohesion
#   2,p,row,col,value          one entry of D^T
#   3,p,row,col,value          one entry of M^-1 D
#   4,p,i,E,R,b
#   5,p,solver,limit,iterations,residual,objective,gamma...
#   6,p,solver,k,maxd,maxdeltalambda      (limit 100 only)
#   7,p,i,body_a,body_b,point_a(3),point_b(3),normal(3),depth,radius,compliance(4)
#   8,p,body,position(3),rotation(4) before the step,active,inverse mass,inverse inertia(9),
#     v(6) before the step,hf(6),M_invk(6)
#   9,p,body,Fc(6)   ChSystemMulticoreNSC::CalculateContactForces with the
#     impulses of APGD after 100 iterations
#  10,p,solver,stage,iterations,residual,objective,gamma...   10 iterations at
#     a stage below the layout (sub-block products, SetR, row clearing)
# The header row 0 ends with step, alpha and contact_recovery_speed.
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
#include "chrono_multicore/solver/ChSolverMulticore.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

static std::shared_ptr<ChContactMaterialNSC> material(float mu, float coh, float compliance, float roll, float spin) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(mu);
    m->SetCohesion(coh);
    m->SetCompliance(compliance);
    m->SetComplianceT(compliance);
    m->SetRollingFriction(roll);
    m->SetSpinningFriction(spin);
    m->SetComplianceRolling(compliance);
    m->SetComplianceSpinning(compliance);
    return m;
}

static void sphere(ChSystemMulticoreNSC& sys, std::shared_ptr<ChContactMaterialNSC> mat, double r, double mass,
                   ChVector3d pos, ChVector3d vel, ChQuaterniond rot, ChVector3d omega) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(mass);
    b->SetInertiaXX(0.4 * mass * r * r * ChVector3d(1, 1, 1));
    b->SetPos(pos);
    b->SetRot(rot);
    b->SetPosDt(vel);
    // SetRot keeps the quaternion derivative: set the spin after it.
    b->SetAngVelParent(omega);
    b->EnableCollision(true);
    utils::AddSphereGeometry(b.get(), mat, r);
    sys.AddBody(b);
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const SolverMode modes[] = {SolverMode::SLIDING, SolverMode::SPINNING, SolverMode::NORMAL};
    for (int p = 0; p < 3; ++p) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        // Tilted gravity: the tangential load makes some contacts slide.
        sys.SetGravitationalAcceleration({2.5, 0.4, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.step_size = 1e-3;
        cfg.solver.solver_mode = modes[p];
        cfg.solver.max_iteration_normal = 0;
        cfg.solver.max_iteration_sliding = 0;
        cfg.solver.max_iteration_spinning = 0;
        cfg.solver.max_iteration_bilateral = 0;
        cfg.solver.tol_speed = 1e-10;
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        const bool spin = p == 1;
        auto ground_mat = material(0.6f, 0, 0, spin ? 0.02f : 0, spin ? 0.01f : 0);
        auto sticky = material(0.8f, 0, 1e-5f, spin ? 0.05f : 0, spin ? 0.03f : 0);
        auto slippery = material(0.1f, 0, 0, spin ? 0.01f : 0, 0);
        auto smooth = material(0, 2.0f, 0, 0, spin ? 0.02f : 0);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        ground->EnableCollision(true);
        utils::AddBoxGeometry(ground.get(), ground_mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
        sys.AddBody(ground);
        const ChQuaterniond unit(1, 0, 0, 0);
        sphere(sys, sticky, 0.1, 1.0, {0, 0, 0.099}, {0, 0, -0.05}, unit, {0, 0, 0});
        sphere(sys, slippery, 0.1, 1.3, {0.3, 0, 0.098}, {0.5, 0, 0}, unit, {0, 0, 0});
        sphere(sys, smooth, 0.12, 2.0, {0.6, 0, 0.1185}, {0, 0.2, 0}, unit, {0, 0, 1.5});
        sphere(sys, slippery, 0.1, 0.7, {0, 0, 0.297}, {0.1, 0, 0}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), {0.3, -0.2, 0.4});
        sphere(sys, sticky, 0.1, 0.9, {0.3, 0.0, 0.2965}, {0, 0, -0.2}, unit, {0, 0, 0});
        sphere(sys, sticky, 0.08, 0.5, {-0.25, 0.1, 0.0792}, {0.2, 0.1, -0.1}, unit, {1, -2, 0.5});
        {
            auto box = chrono_types::make_shared<ChBody>();
            box->SetMass(2);
            box->SetInertiaXX({0.02, 0.03, 0.04});
            box->SetInertiaXY({0.002, -0.001, 0.0015});
            box->SetPos({1.0, 0.2, 0.0592});
            box->SetRot(QuatFromAngleZ(0.3));
            box->SetPosDt({-0.1, 0.05, 0});
            box->SetAngVelParent({0, 0, 0.4});
            box->EnableCollision(true);
            utils::AddBoxGeometry(box.get(), sticky, ChVector3d(0.2, 0.16, 0.12));
            sys.AddBody(box);
        }
        std::vector<ChVector3d> lin, ang, pos;
        std::vector<ChQuaterniond> rot;
        for (auto& b : sys.GetBodies()) {
            pos.push_back(b->GetPos());
            rot.push_back(b->GetRot());
            lin.push_back(b->GetPosDt());
            ang.push_back(b->GetAngVelLocal());
        }
        sys.DoStepDynamics(cfg.step_size);

        auto* dm = sys.data_manager;
        const uint nc = dm->cd_data->num_rigid_contacts;
        const uint ncon = dm->num_constraints;
        const auto& h = dm->host_data;
        out << "0," << p << ',' << int(modes[p]) << ',' << nc << ',' << dm->num_dof << ',' << ncon << ','
            << dm->settings.solver.tol_speed << ',' << cfg.step_size << ',' << cfg.solver.alpha << ','
            << cfg.solver.contact_recovery_speed << '\n';
        for (uint i = 0; i < nc; ++i) {
            const real3 f = h.fric_rigid_rigid[i];
            out << "1," << p << ',' << i << ',' << f.x << ',' << f.y << ',' << f.z << ',' << h.coh_rigid_rigid[i] << '\n';
        }
        for (int k = 0; k < h.D_T.outerSize(); ++k)
            for (SparseMatrixType::InnerIterator it(h.D_T, k); it; ++it)
                out << "2," << p << ',' << it.row() << ',' << it.col() << ',' << it.value() << '\n';
        for (int k = 0; k < h.M_invD.outerSize(); ++k)
            for (SparseMatrixType::InnerIterator it(h.M_invD, k); it; ++it)
                out << "3," << p << ',' << it.row() << ',' << it.col() << ',' << it.value() << '\n';
        for (uint i = 0; i < ncon; ++i)
            out << "4," << p << ',' << i << ',' << h.E[i] << ',' << h.R_full[i] << ',' << h.b[i] << '\n';
        const auto& cd = *dm->cd_data;
        for (uint i = 0; i < nc; ++i) {
            const real4 c = h.compliance_rigid_rigid[i];
            out << "7," << p << ',' << i << ',' << cd.bids_rigid_rigid[i].x << ',' << cd.bids_rigid_rigid[i].y;
            for (const real3& v : {cd.cpta_rigid_rigid[i], cd.cptb_rigid_rigid[i], cd.norm_rigid_rigid[i]})
                out << ',' << v.x << ',' << v.y << ',' << v.z;
            out << ',' << cd.dpth_rigid_rigid[i] << ',' << cd.erad_rigid_rigid[i] << ',' << c.x << ',' << c.y << ',' << c.z << ',' << c.w
                << '\n';
        }
        for (uint i = 0; i < dm->num_rigid_bodies; ++i) {
            auto body = sys.GetBodies()[i];
            // pos_rigid and rot_rigid hold the state after the step.
            const ChVector3d x = pos[i];
            const ChQuaterniond q = rot[i];
            const ChMatrix33<> J = body->GetInvInertia();
            out << "8," << p << ',' << i << ',' << x.x() << ',' << x.y() << ',' << x.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2()
                << ',' << q.e3()
                << ',' << int(h.active_rigid[i]) << ',' << 1.0 / body->GetMass();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    out << ',' << J(r, c);
            const ChVector3d v6[2] = {lin[i], ang[i]};
            for (const auto& v : v6)
                out << ',' << v.x() << ',' << v.y() << ',' << v.z();
            for (int k = 0; k < 6; ++k)
                out << ',' << h.hf[6 * i + k];
            for (int k = 0; k < 6; ++k)
                out << ',' << h.M_invk[6 * i + k];
            out << '\n';
        }

        dm->settings.solver.local_solver_mode = dm->settings.solver.solver_mode;
        ChSchurProduct schur;
        schur.Setup(dm);
        ChProjectConstraints project;
        project.Setup(dm);
        for (int s = 0; s < 8; ++s) {
            for (uint limit : {1u, 10u, 100u}) {
                std::unique_ptr<ChSolverMulticore> solver;
                switch (s) {
                    case 0: solver.reset(new ChSolverMulticoreAPGD()); break;
                    case 1: solver.reset(new ChSolverMulticoreAPGDREF()); break;
                    case 2: solver.reset(new ChSolverMulticoreBB()); break;
                    case 3: solver.reset(new ChSolverMulticoreSPGQP()); break;
                    case 4: solver.reset(new ChSolverMulticoreJacobi()); break;
                    case 5: solver.reset(new ChSolverMulticoreGS()); break;
                    case 6: solver.reset(new ChSolverMulticoreCG()); break;
                    default: solver.reset(new ChSolverMulticoreMinRes()); break;
                }
                solver->Setup(dm);
                solver->rigid_rigid = dm->rigid_rigid;
                solver->bilateral = dm->bilateral;
                solver->current_iteration = 0;
                dm->measures.solver.residual = 0;
                dm->measures.solver.objective_value = 0;
                dm->measures.solver.maxd_hist.clear();
                dm->measures.solver.maxdeltalambda_hist.clear();
                VectorType gamma = VectorType::Zero(ncon);
                const uint iterations = solver->Solve(schur, project, limit, ncon, h.R_full, gamma);
                out << "5," << p << ',' << s << ',' << limit << ',' << iterations << ',' << dm->measures.solver.residual << ','
                    << dm->measures.solver.objective_value;
                for (uint i = 0; i < ncon; ++i)
                    out << ',' << gamma[i];
                out << '\n';
                if (s == 0 && limit == 100) {
                    dm->host_data.gamma = gamma;
                    sys.CalculateContactForces();
                    for (uint i = 0; i < dm->num_rigid_bodies; ++i) {
                        out << "9," << p << ',' << i;
                        for (int k = 0; k < 6; ++k)
                            out << ',' << dm->host_data.Fc[6 * i + k];
                        out << '\n';
                    }
                }
                if (limit == 100)
                    for (size_t k = 0; k < dm->measures.solver.maxd_hist.size(); ++k)
                        out << "6," << p << ',' << s << ',' << k << ',' << dm->measures.solver.maxd_hist[k] << ','
                            << dm->measures.solver.maxdeltalambda_hist[k] << '\n';
            }
        }
        // Stages below the layout: R restricted as SetR does.
        for (int stage = 0; stage < int(modes[p]); ++stage) {
            if (modes[p] == SolverMode::NORMAL)
                break;
            dm->settings.solver.local_solver_mode = SolverMode(stage);
            const uint keep = (stage == 0 ? 1 : 3) * nc;
            VectorType r = VectorType::Zero(ncon);
            r.head(keep) = h.R_full.head(keep);
            for (int s = 0; s < 8; ++s) {
                std::unique_ptr<ChSolverMulticore> solver;
                switch (s) {
                    case 0: solver.reset(new ChSolverMulticoreAPGD()); break;
                    case 1: solver.reset(new ChSolverMulticoreAPGDREF()); break;
                    case 2: solver.reset(new ChSolverMulticoreBB()); break;
                    case 3: solver.reset(new ChSolverMulticoreSPGQP()); break;
                    case 4: solver.reset(new ChSolverMulticoreJacobi()); break;
                    case 5: solver.reset(new ChSolverMulticoreGS()); break;
                    case 6: solver.reset(new ChSolverMulticoreCG()); break;
                    default: solver.reset(new ChSolverMulticoreMinRes()); break;
                }
                solver->Setup(dm);
                solver->rigid_rigid = dm->rigid_rigid;
                solver->current_iteration = 0;
                dm->measures.solver.residual = 0;
                dm->measures.solver.objective_value = 0;
                // A nonzero start shows the clearing of the rows above the stage.
                VectorType gamma = VectorType::Constant(ncon, 0.01);
                const uint iterations = solver->Solve(schur, project, 10, ncon, r, gamma);
                out << "10," << p << ',' << s << ',' << stage << ',' << iterations << ',' << dm->measures.solver.residual << ','
                    << dm->measures.solver.objective_value;
                for (uint i = 0; i < ncon; ++i)
                    out << ',' << gamma[i];
                out << '\n';
            }
            dm->settings.solver.local_solver_mode = dm->settings.solver.solver_mode;
        }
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-solvers.csv" >/dev/null
