#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-run.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# What ChSystemMulticore keeps about its run: the timers of a step, the
# thread counts and the contact container. Records of multicore-run.csv, by
# their first value (no header):
#   0  the values of LOG_NONE, LOG_INFO, LOG_TRACE, LOG_WARNING, LOG_ERROR
#   1  scene, step, then the runs of the timers step, update, collision,
#      advance, ChIterativeSolverMulticore_Setup, _Matrices, _Solve and _Stab
#      and ChIterativeSolverMulticoreSMC_ProcessContact in that step, the
#      contacts, the bilateral rows and GetTimerSetup. Scenes: 0 NSC, a
#      sphere above a floor; 1 NSC, the sphere on the floor and two shafts
#      with a gear; 2 scene 1 with SolveSystem after one step; 3 to 5 SMC,
#      the sphere above the floor, on it, and on it with the gear
#   2  min, max, call, seconds, current_threads and omp_get_max_threads after
#      a call of RecomputeThreads with that time of the timer "step", after
#      EnableThreadTuning(min, max)
#   3  the three arguments of SetNumThreads, GetNumThreadsChrono,
#      -Collision, -Eigen and omp_get_max_threads
#   4  smooth (0 or 1), case, the calls of the AddContactCallback of the
#      first and of the second container in one step with a contact. Case 0:
#      the first container; 1: SetContactContainer with the second of the
#      same type; 2: with a second of the other type, which the system
#      ignores, while its callback has already replaced the first one: every
#      container registers in the data manager of the system; 3 and 4: as 1
#      and 2 with a second container that registers no callback, so that the
#      first callback stays
# multicore-run.txt holds PrintStepStats of scene 5 and of scene 1, with a
# line of ten "=" between them, after a step whose timers were set to the
# times that a clock gives which reads k^2 ms at its reading k. The compiled
# system never starts "collision_broad" and "collision_narrow"; they are set
# to the times of the collision system.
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
#include "chrono_multicore/collision/ChContactContainerMulticoreNSC.h"
#include "chrono_multicore/collision/ChContactContainerMulticoreSMC.h"
#include "chrono/collision/multicore/ChCollisionSystemMulticore.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <omp.h>
#include <sstream>
using namespace chrono;
static_assert(sizeof(real) == 8);

template <class Material>
static void build(ChSystemMulticore& sys, bool contact, bool gear) {
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    sys.GetSettings()->collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
    auto mat = chrono_types::make_shared<Material>();
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(floor);
    auto ball = chrono_types::make_shared<ChBody>();
    ball->SetPos({0, 0, contact ? 0.0999 : 1.0});
    ball->EnableCollision(true);
    utils::AddSphereGeometry(ball.get(), mat, 0.1);
    sys.AddBody(ball);
    if (gear) {
        std::shared_ptr<ChShaft> s[2];
        for (auto& shaft : s) {
            shaft = chrono_types::make_shared<ChShaft>();
            sys.AddShaft(shaft);
        }
        auto g = chrono_types::make_shared<ChShaftsGear>();
        g->Initialize(s[0], s[1]);
        g->SetTransmissionRatio(2);
        sys.Add(g);
    }
}

static void runs(std::ofstream& out, ChSystemMulticore& sys, int scene, int step) {
    auto& t = sys.data_manager->system_timer;
    out << "1," << scene << ',' << step;
    for (const char* name : {"step", "update", "collision", "advance", "ChIterativeSolverMulticore_Setup", "ChIterativeSolverMulticore_Matrices",
                             "ChIterativeSolverMulticore_Solve", "ChIterativeSolverMulticore_Stab"})
        out << ',' << t.GetRuns(name);
    const char* contact = "ChIterativeSolverMulticoreSMC_ProcessContact";
    out << ',' << (scene < 3 ? 0 : t.GetRuns(contact));
    out << ',' << sys.data_manager->cd_data->num_rigid_contacts << ',' << sys.GetNumConstraintsBilateral() << ',' << sys.GetTimerSetup() << '\n';
}

static void set_time(ChSystemMulticore& sys, const char* name, double ms) {
    auto& timer = sys.data_manager->system_timer.timer_list[name].timer;
    timer.m_running = false;
    timer.m_total = std::chrono::duration<double>(ms * 1e-3);
}

static std::string stats(ChSystemMulticore& sys) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    sys.PrintStepStats();
    std::cout.flush();
    std::cout.rdbuf(old);
    return text.str();
}

struct Counter : ChContactContainer::AddContactCallback {
    int calls = 0;
    void OnAddContact(const ChCollisionInfo&, ChContactMaterialComposite* const) override { ++calls; }
};

template <class System, class Material, class Own, class Other>
static void containers(std::ofstream& out, int smooth) {
    for (int c = 0; c < 5; ++c) {
        System sys;
        build<Material>(sys, true, false);
        auto a = chrono_types::make_shared<Counter>();
        auto b = chrono_types::make_shared<Counter>();
        auto first = chrono_types::make_shared<Own>(sys.data_manager);
        first->RegisterAddContactCallback(a);
        sys.SetContactContainer(first);
        if (c == 1) {
            auto second = chrono_types::make_shared<Own>(sys.data_manager);
            second->RegisterAddContactCallback(b);
            sys.SetContactContainer(second);
        } else if (c == 2) {
            auto second = chrono_types::make_shared<Other>(sys.data_manager);
            second->RegisterAddContactCallback(b);
            sys.SetContactContainer(second);
        } else if (c == 3) {
            sys.SetContactContainer(chrono_types::make_shared<Own>(sys.data_manager));
        } else if (c == 4) {
            sys.SetContactContainer(chrono_types::make_shared<Other>(sys.data_manager));
        }
        sys.DoStepDynamics(1e-3);
        out << "4," << smooth << ',' << c << ',' << a->calls << ',' << b->calls << '\n';
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]), text(argv[2]);
    out << std::setprecision(17);
    out << 0;
    for (auto level : {LoggingLevel::LOG_NONE, LoggingLevel::LOG_INFO, LoggingLevel::LOG_TRACE, LoggingLevel::LOG_WARNING, LoggingLevel::LOG_ERROR})
        out << ',' << (int)level;
    out << '\n';
    std::string nsc_text;
    for (int scene = 0; scene < 3; ++scene) {
        ChSystemMulticoreNSC sys;
        build<ChContactMaterialNSC>(sys, scene > 0, scene > 0);
        sys.step = 1e-3;
        // SolveSystem reads the lists that AdvanceDynamics hands to the data
        // manager (ChSystemMulticore.cpp:79) and crashes before the first step.
        if (scene == 2)
            sys.DoStepDynamics(1e-3);
        for (int k = 1; k <= 2; ++k) {
            if (scene == 2)
                sys.SolveSystem();
            else
                sys.DoStepDynamics(1e-3);
            runs(out, sys, scene, k);
        }
        if (scene == 1) {
            for (auto& t : sys.data_manager->system_timer.timer_list)
                set_time(sys, t.first.c_str(), 0);
            set_time(sys, "step", 483);
            set_time(sys, "update", 46);
            set_time(sys, "collision", 65);
            set_time(sys, "collision_broad", 11);
            set_time(sys, "collision_narrow", 15);
            set_time(sys, "advance", 261);
            set_time(sys, "ChIterativeSolverMulticore_Setup", 23);
            set_time(sys, "ChIterativeSolverMulticore_Matrices", 27);
            set_time(sys, "ChIterativeSolverMulticore_Solve", 99);
            set_time(sys, "ChIterativeSolverMulticore_Stab", 33);
            nsc_text = stats(sys);
        }
    }
    for (int scene = 3; scene < 6; ++scene) {
        ChSystemMulticoreSMC sys;
        build<ChContactMaterialSMC>(sys, scene > 3, scene == 5);
        for (int k = 1; k <= 2; ++k) {
            sys.DoStepDynamics(1e-4);
            runs(out, sys, scene, k);
        }
        if (scene == 5) {
            set_time(sys, "step", 483);
            set_time(sys, "update", 46);
            set_time(sys, "collision", 65);
            set_time(sys, "advance", 261);
            set_time(sys, "ChIterativeSolverMulticoreSMC_ProcessContact", 23);
            set_time(sys, "ChIterativeSolverMulticore_Setup", 27);
            set_time(sys, "ChIterativeSolverMulticore_Matrices", 31);
            set_time(sys, "ChIterativeSolverMulticore_Stab", 35);
            auto cs = std::static_pointer_cast<ChCollisionSystemMulticore>(sys.GetCollisionSystem());
            cs->m_timer_broad.m_total = std::chrono::duration<double>(11e-3);
            cs->m_timer_narrow.m_total = std::chrono::duration<double>(15e-3);
            text << stats(sys) << "==========\n" << nsc_text;
        }
    }
    const int limits[4][2] = {{1, 8}, {3, 4}, {1, 3}, {1, 6}};
    for (auto& l : limits) {
        ChSystemMulticoreNSC sys;
        sys.EnableThreadTuning(l[0], l[1]);
        for (int k = 1; k <= 260; ++k) {
            // Longer steps from call 100 to 130 and shorter ones after 170.
            const double seconds = (k < 100 ? 1.0 / (100 + k) : k < 130 ? 0.03 + 1e-4 * k : k < 170 ? 0.01 : 0.7 / k) * (1 + 0.1 * (k % 3));
            set_time(sys, "step", 1e3 * seconds);
            const double read = sys.data_manager->system_timer.GetTime("step");
            sys.RecomputeThreads();
            out << "2," << l[0] << ',' << l[1] << ',' << k << ',' << read << ',' << sys.current_threads << ',' << omp_get_max_threads() << '\n';
        }
    }
    const int counts[4][3] = {{2, 4, 1}, {3, 7, 0}, {1, 0, 5}, {4, -1, -2}};
    for (auto& c : counts) {
        ChSystemMulticoreNSC sys;
        sys.SetNumThreads(c[0], c[1], c[2]);
        out << "3," << c[0] << ',' << c[1] << ',' << c[2] << ',' << sys.GetNumThreadsChrono() << ',' << sys.GetNumThreadsCollision() << ','
            << sys.GetNumThreadsEigen() << ',' << omp_get_max_threads() << '\n';
    }
    containers<ChSystemMulticoreNSC, ChContactMaterialNSC, ChContactContainerMulticoreNSC, ChContactContainerMulticoreSMC>(out, 0);
    containers<ChSystemMulticoreSMC, ChContactMaterialSMC, ChContactContainerMulticoreSMC, ChContactContainerMulticoreNSC>(out, 1);
    out.close();
    text.close();
    return out && text ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -fno-access-control -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-run.csv" "$out/multicore-run.txt" >/dev/null
