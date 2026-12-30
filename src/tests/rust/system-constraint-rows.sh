#!/usr/bin/env bash
# The archived table records the pre-fix slider multipliers in scene 17 before #729. Use a matching historical core to replay it.
# Usage: bash system-constraint-rows.sh BUILD OUT
# Scene 9 includes the lower and upper stop reactions after scatter and after scaling by 0.5 (#430).
# The constraint rows that a ChSystem reads from its links, one scene for each link type and one scene of several links.
# Two moving bodies hold the link; from stage 1 on they stand where the constraints are violated.
# Each row: scene, stage, time, counts (all, bilateral, unilateral), x (7 per body), v (6 per body),
# C, Ct, then Cq row by row (6 columns per body, 12 per row), then one value per row for each of:
# 0.75 C with the clamp 0.05, 2 Ct, the multipliers L, L gathered after a scatter,
# the descriptor bias after ConstraintsBiLoad_C(0.75, 0.05, true), after ConstraintsBiLoad_Ct(2) on top of it, and
# the multipliers gathered after ConstraintsFetch_react(0.5) with L in the descriptor.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system-constraint-rows.cpp" <<'CPP'
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockScrew.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using Bodies = std::vector<std::shared_ptr<ChBody>>;
using Build = std::function<void(ChSystemNSC&, Bodies&)>;

const ChFramed JOINT(ChVector3d(0.5, 0.25, -0.125), QuatFromAngleX(0.4) * QuatFromAngleY(-0.3));

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

template <class T>
Build joint(bool swap = false) {
    return [swap](ChSystemNSC& sys, Bodies& b) {
        auto link = chrono_types::make_shared<T>();
        link->Initialize(b[swap ? 1 : 0], b[swap ? 0 : 1], JOINT);
        sys.AddLink(link);
    };
}

Build distance(ChLinkDistance::Mode mode) {
    return [mode](ChSystemNSC& sys, Bodies& b) {
        auto link = chrono_types::make_shared<ChLinkDistance>();
        link->Initialize(b[0], b[1], true, {0.25, -0.125, 0.375}, {0.75, 0.25, 0}, false, 1.5, mode);
        sys.AddLink(link);
    };
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<Build> scenes = {
        distance(ChLinkDistance::Mode::BILATERAL),
        distance(ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE),
        distance(ChLinkDistance::Mode::UNILATERAL_MINDISTANCE),
        joint<ChLinkLockSpherical>(),
        joint<ChLinkMateSpherical>(),
        joint<ChLinkLockRevolute>(),
        joint<ChLinkLockLock>(),
        joint<ChLinkMateFix>(),
        joint<ChLinkLockPrismatic>(true),
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkLockPrismatic>();
            link->Initialize(b[1], b[0], JOINT);
            link->LimitZ().SetActive(true);
            link->LimitZ().SetMin(-0.01);
            link->LimitZ().SetMax(0.02);
            sys.AddLink(link);
        },
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkLockScrew>();
            link->SetThread(0.25);
            link->Initialize(b[1], b[0], JOINT);
            sys.AddLink(link);
        },
        joint<ChLinkLockCylindrical>(true),
        joint<ChLinkLockPlanar>(true),
        joint<ChLinkLockPointLine>(true),
        joint<ChLinkLockPointPlane>(true),
        joint<ChLinkLockRevolutePrismatic>(true),
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
            link->Initialize(b[0], b[1], JOINT.GetCoordsys(), 0.4);
            sys.AddLink(link);
        },
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkRevoluteTranslational>();
            link->Initialize(b[0], b[1], JOINT.GetCoordsys(), 0.4);
            sys.AddLink(link);
        },
        joint<ChLinkUniversal>(),
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkLockLinActuator>();
            link->Initialize(b[0], b[1], false, ChFramed({0.5, 0.25, -0.125}), ChFramed({1., 0.75, 0.25}));
            link->SetActuatorFunction(chrono_types::make_shared<ChFunctionRamp>(0.1, 0.5));
            link->SetDistanceOffset(0.75);
            sys.AddLink(link);
        },
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkMotionImposed>();
            link->Initialize(b[0], b[1], JOINT);
            auto pos = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
            pos->SetFunctionX(chrono_types::make_shared<ChFunctionRamp>(0.02, 0.1));
            pos->SetFunctionY(chrono_types::make_shared<ChFunctionRamp>(0., -0.2));
            pos->SetFunctionZ(chrono_types::make_shared<ChFunctionRamp>(0.01, 0.3));
            link->SetPositionFunction(pos);
            sys.AddLink(link);
        },
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
            link->Initialize(b[0], b[1], JOINT);
            link->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(2.));
            link->SetAngleOffset(0.1);
            sys.AddLink(link);
        },
        [](ChSystemNSC& sys, Bodies& b) {
            auto link = chrono_types::make_shared<ChLinkMotorLinearPosition>();
            link->Initialize(b[1], b[0], JOINT);
            link->SetMotionFunction(chrono_types::make_shared<ChFunctionRamp>(0.02, 0.5));
            sys.AddLink(link);
        },
        // Rows of several links follow the order of the links.
        [](ChSystemNSC& sys, Bodies& b) {
            distance(ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE)(sys, b);
            joint<ChLinkLockRevolute>()(sys, b);
            joint<ChLinkMateSpherical>()(sys, b);
            joint<ChLinkUniversal>()(sys, b);
        },
    };
    for (size_t scene = 0; scene < scenes.size(); ++scene) {
        ChSystemNSC sys;
        Bodies bodies;
        const ChVector3d places[2] = {{0.125, -0.25, 0.375}, {1.25, 0.5, -0.25}};
        const ChQuaterniond turns[2] = {QuatFromAngleY(0.3) * QuatFromAngleX(0.1),
                                        QuatFromAngleZ(-0.5) * QuatFromAngleX(0.2)};
        for (int i = 0; i < 2; ++i) {
            auto body = chrono_types::make_shared<ChBody>();
            body->SetMass(1.25 + i);
            body->SetInertiaXX({0.75 + i, 1.5 + i, 2.25 + i});
            body->SetPos(places[i]);
            body->SetRot(turns[i]);
            sys.AddBody(body);
            bodies.push_back(body);
        }
        scenes[scene](sys, bodies);
        for (int stage = 0; stage < 3; ++stage) {
            const double time = 0.125 * stage;
            for (int i = 0; i < 2; ++i) {
                double e = stage * (i ? -0.02 : 0.03);
                bodies[i]->SetPos(places[i] + ChVector3d(e, -2 * e, 0.5 * e));
                bodies[i]->SetRot(QuatFromAngleX(1.5 * e) * turns[i] * QuatFromAngleZ(-e));
                bodies[i]->SetPosDt({0.25 + i, -0.5, 0.125 * i});
                bodies[i]->SetAngVelLocal({-0.25, 0.5 * i, 0.75});
            }
            sys.SetChTime(time);
            sys.Setup();
            sys.Update(time, UpdateFlags::UPDATE_ALL);
            // The columns of the bodies in Cq get their offsets here.
            sys.DescriptorPrepareInject();
            const unsigned n = sys.GetNumConstraints();
            ChState x(&sys);
            ChStateDelta v(&sys), a(&sys);
            sys.StateSetup(x, v, a);
            double t;
            sys.StateGather(x, v, t);
            sys.LoadConstraintJacobians();
            ChVectorDynamic<> c(n), ct(n);
            c.setZero();
            ct.setZero();
            sys.LoadConstraint_C(c, 1., 0.);
            sys.LoadConstraint_Ct(ct, 1., 0.);
            std::cout << scene << ',' << stage << ',' << t << ',' << n << ',' << sys.GetNumConstraintsBilateral() << ','
                      << sys.GetNumConstraintsUnilateral();
            // A speed motor adds a variable of its own after the bodies.
            emit(x.head(14));
            emit(v.head(12));
            emit(c);
            emit(ct);
            for (unsigned i = 0; i < n; ++i) {
                ChVectorDynamic<> unit(n), row(sys.GetNumCoordsVelLevel());
                unit.setZero();
                row.setZero();
                unit[i] = 1;
                sys.LoadResidual_CqL(row, unit, 1.);
                emit(row.head(12));
            }
            ChVectorDynamic<> scaled(n), rates(n), l(n), gathered(n), zero(n), biases(n);
            scaled.setZero();
            rates.setZero();
            gathered.setZero();
            zero.setZero();
            sys.LoadConstraint_C(scaled, 0.75, 0., true, 0.05);
            sys.LoadConstraint_Ct(rates, 2., 0.);
            for (unsigned i = 0; i < n; ++i)
                l[i] = 0.5 * i - 0.75;
            sys.StateScatterReactions(l);
            sys.StateGatherReactions(gathered);
            emit(scaled);
            emit(rates);
            emit(l);
            emit(gathered);
            ChVectorDynamic<> r(sys.GetNumCoordsVelLevel());
            r.setZero();
            sys.IntToDescriptor(0, v, r, 0, l, zero);
            auto& rows = sys.GetSystemDescriptor()->GetConstraints();
            auto bias = [&] {
                unsigned k = 0;
                for (auto* row : rows)
                    if (row->IsActive())
                        biases[k++] = row->GetRightHandSide();
                emit(biases);
            };
            sys.ConstraintsBiReset();
            sys.ConstraintsBiLoad_C(0.75, 0.05, true);
            bias();
            sys.ConstraintsBiLoad_Ct(2.);
            bias();
            sys.ConstraintsFetch_react(0.5);
            sys.StateGatherReactions(gathered);
            emit(gathered);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$out/system-constraint-rows.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system-constraint-rows"
"$out/system-constraint-rows" > "$out/system-constraint-rows.csv"
