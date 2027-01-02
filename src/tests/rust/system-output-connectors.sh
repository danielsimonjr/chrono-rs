#!/usr/bin/env bash
# Usage: bash system-output-connectors.sh BUILD OUT [--trajectory|--spherical|--revolute|--universal|--weld|--actuator|--spline|--pulley|--gear|--clearance|--prismatic|--slider|--screw]
# cpp.csv: sample, six multipliers, then the revolute-translational and revolute-spherical
# reactions (force 1, force 2, torque 1, torque 2, each xyz) and violations (4 then 2).
# Sample 0 combines all rows. Samples 1-6 isolate each row after a 1/8 m slide.
# Sample 7 unloads both connectors.
# --trajectory: sample, three multipliers, then trajectory reactions and three violations.
# The line parameter wraps after the second sample. The bodies turn after the fourth.
# --spherical: the same 19 columns for a ChLinkLockSpherical. Turn both bodies
# independently, repeat each basis load and finish with zero multipliers.
# --revolute: five multipliers and five violations with a rotated hinge frame.
# --weld: six multipliers and six violations for a ChLinkLockLock.
# --universal: four rows for a ChLinkUniversal in a rotated frame.
# --actuator: one row for an actuator with a ramp and distance offset.
# --spline: two transverse rows for a follower on a straight line segment.
# Exercise every row of these six cases before and after rotating both bodies.
# --pulley: one belt row between unequal radii with offset, rotating shafts.
# --gear: a phased tooth row. A visual update places the two markers once,
# then physics-only updates carry them with the two bodies.
# --clearance: two rotation rows and the upper stop. The C++ solver has an
# extra unused lower stop. GetConstraintViolation includes only the mask rows.
# --prismatic: five alignment rows and both travel stops. The guide is marker 2.
# --slider: no travel stops. Include the five equivalent multipliers at the
# slider mass center, obtained from the C++ constraint Jacobian.
# --screw: two leads, each with 25 samples. After sample and thread,
# five equivalent compact rows from Cq^T L, marker loads and five gaps.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-connectors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
case ${3:-} in
    "") mode=() ;;
    --trajectory) mode=(trajectory) ;;
    --spherical) mode=(spherical) ;;
    --revolute) mode=(revolute) ;;
    --universal) mode=(universal) ;;
    --actuator) mode=(actuator) ;;
    --spline) mode=(spline) ;;
    --screw) mode=(right) ;;
    --slider) mode=(slider) ;;
    --prismatic) mode=(prismatic) ;;
    --clearance) mode=(clearance) ;;
    --gear) mode=(gear) ;;
    --pulley) mode=(pulley) ;;
    --weld) mode=(weld) ;;
    *) echo "Expected --trajectory, --spherical, --revolute, --universal, --weld, --actuator, --spline, --pulley, --gear, --clearance, --prismatic, --slider, --screw or no option" >&2; exit 1 ;;
esac
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkLockPointSpline.h"
#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChLinkLockGear.h"
#include "chrono/physics/ChLinkLockPulley.h"
#include "chrono/physics/ChLinkLockScrew.h"
#include "chrono/physics/ChLinkLockTrajectory.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

int main(int argc, char** argv) {
    const bool spherical = argc == 2 && std::string(argv[1]) == "spherical";
    const bool revolute = argc == 2 && std::string(argv[1]) == "revolute";
    const bool weld = argc == 2 && std::string(argv[1]) == "weld";
    const bool universal = argc == 2 && std::string(argv[1]) == "universal";
    const bool actuator = argc == 2 && std::string(argv[1]) == "actuator";
    const bool spline = argc == 2 && std::string(argv[1]) == "spline";
    const bool pulley = argc == 2 && std::string(argv[1]) == "pulley";
    const bool screw = argc == 2 && (std::string(argv[1]) == "right" || std::string(argv[1]) == "left");
    const double lead = screw && std::string(argv[1]) == "left" ? -CH_PI / 4 : CH_PI / 4;
    const bool slider = argc == 2 && std::string(argv[1]) == "slider";
    const bool prismatic = argc == 2 && std::string(argv[1]) == "prismatic";
    const bool clearance = argc == 2 && std::string(argv[1]) == "clearance";
    const bool gear = argc == 2 && std::string(argv[1]) == "gear";
    const bool repeat_rows = spherical || revolute || weld || universal || actuator || spline || pulley || gear || clearance || prismatic || slider || screw;
    const bool single = argc == 2;
    const bool trajectory = single && !repeat_rows;
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({-0.5, 0.25, 0});
    b->SetPos({1, -0.25, 0.5});
    a->SetRot({0.5, 0.5, 0.5, 0.5});
    b->SetRot({0.5, -0.5, -0.5, -0.5});
    sys.AddBody(a);
    sys.AddBody(b);
    const auto nut_mount = a->GetRot().GetConjugate() * b->GetRot();
    const auto nut_arm = b->TransformPointParentToLocal({0.25, -0.5, 0.125});
    if (revolute) {
        auto link = chrono_types::make_shared<ChLinkLockRevolute>();
        link->Initialize(a, b, ChFramed({0.25, -0.5, 0.125}, ChQuaterniond(0.5, -0.5, 0.5, 0.5)));
        link->SetName("hinge");
        sys.AddLink(link);
    } else if (actuator) {
        auto link = chrono_types::make_shared<ChLinkLockLinActuator>();
        link->Initialize(a, b, false, ChFramed({0.25, -0.5, 1.625}), ChFramed({0.25, -0.125, 1.625}));
        link->SetActuatorFunction(chrono_types::make_shared<ChFunctionRamp>(0.25, 0.5));
        link->SetDistanceOffset(0.125);
        link->SetName("actuator");
        sys.AddLink(link);
    } else if (screw) {
        auto link = chrono_types::make_shared<ChLinkLockScrew>();
        link->SetThread(lead);
        link->Initialize(b, a, ChFramed({0.25, -0.5, 0.125}, a->GetRot()));
        link->SetName("screw");
        sys.AddLink(link);
    } else if (prismatic || slider) {
        auto link = chrono_types::make_shared<ChLinkLockPrismatic>();
        // Rust installs the guide on A and the slider on B. Chrono takes the slider first.
        link->Initialize(b, a, ChFramed({0.25, -0.5, 0.125}, a->GetRot()));
        if (prismatic) {
            auto& stop = link->LimitZ();
            stop.SetMin(-0.25);
            stop.SetMax(0.125);
            stop.SetActive(true);
        }
        link->SetName(slider ? "slider" : "prismatic");
        sys.AddLink(link);
    } else if (clearance) {
        auto link = chrono_types::make_shared<ChLinkLockClearance>();
        link->Initialize(a, b, false, ChFramed({0.25, -0.5, 0.125}), ChFramed({0.125, -0.5, -0.25}));
        link->SetClearance(0.125);
        link->SetName("clearance");
        sys.AddLink(link);
    } else if (gear) {
        auto link = chrono_types::make_shared<ChLinkLockGear>();
        link->Initialize(a, b, ChFramed(a->GetPos()));
        link->SetFrameShaft1(ChFramed(VNULL, a->GetRot().GetConjugate()));
        link->SetFrameShaft2(ChFramed(VNULL, b->GetRot().GetConjugate()));
        link->SetTransmissionRatio(0.5);
        link->SetPhase(0.3);
        link->SetPressureAngle(0.2);
        link->SetPitchAngle(-0.15);
        link->SetEnforcePhase(true);
        link->SetName("gear");
        sys.AddLink(link);
    } else if (pulley) {
        auto link = chrono_types::make_shared<ChLinkLockPulley>();
        link->Initialize(a, b, ChFramed(a->GetPos()));
        // Both rotations permute the coordinates. The diagonal stays parallel on the two shafts.
        const auto axis = QuatFromAngleAxis(std::acos(1.0 / std::sqrt(3.0)), ChVector3d(-1, 1, 0).GetNormalized());
        link->SetFrameShaft1(ChFramed({0.125, 0, 0}, axis));
        link->SetFrameShaft2(ChFramed({0, 0.125, 0}, axis));
        link->SetRadius1(0.375);
        link->SetRadius2(0.25);
        link->SetEnforcePhase(false);
        link->SetName("pulley");
        sys.AddLink(link);
    } else if (spline) {
        auto link = chrono_types::make_shared<ChLinkLockPointSpline>();
        auto line = chrono_types::make_shared<ChLineSegment>(ChVector3d(-2, 0.5, 0), ChVector3d(2, 0.5, 0));
        link->Initialize(a, b, ChFramed({0.25, -0.5, 0.125}));
        link->SetTrajectory(line);
        link->SetName("spline");
        sys.AddLink(link);
    } else if (universal) {
        auto link = chrono_types::make_shared<ChLinkUniversal>();
        link->Initialize(a, b, ChFramed({0.25, -0.5, 0.125}, ChQuaterniond(0.5, -0.5, 0.5, 0.5)));
        link->SetName("cardan");
        sys.AddLink(link);
    } else if (weld) {
        auto link = chrono_types::make_shared<ChLinkLockLock>();
        link->Initialize(a, b, ChFramed({0.25, -0.5, 0.125}, QUNIT));
        link->SetName("weld");
        sys.AddLink(link);
    } else if (spherical) {
        auto link = chrono_types::make_shared<ChLinkLockSpherical>();
        link->Initialize(a, b, ChFramed({0.25, -0.5, 0.125}, QUNIT));
        link->SetName("pivot");
        sys.AddLink(link);
    } else if (trajectory) {
        auto link = chrono_types::make_shared<ChLinkLockTrajectory>();
        auto line = chrono_types::make_shared<ChLineSegment>(ChVector3d(-0.25, 0.5, 0), ChVector3d(0.75, 0, 0.5));
        link->Initialize(a, b, ChVector3d(0.25, -0.5, 0.125), line);
        link->SetTimeLaw(chrono_types::make_shared<ChFunctionRamp>(0.8125, 1));
        link->WrapTimeLaw(true);
        link->SetName("path");
        sys.AddLink(link);
    } else {
        const ChVector3d pivot(0.25, -0.5, 0.125);
        auto slide = chrono_types::make_shared<ChLinkRevoluteTranslational>();
        slide->Initialize(a, b, false, pivot, VECT_X, pivot + VECT_Y + 0.5 * VECT_Z, VECT_Y, VECT_Z);
        slide->SetName("slide");
        sys.AddLink(slide);
        auto ball = chrono_types::make_shared<ChLinkRevoluteSpherical>();
        ball->Initialize(a, b, false, pivot, VECT_X, pivot + VECT_Y);
        ball->SetName("ball");
        sys.AddLink(ball);
    }
    sys.Setup();
    std::cout << std::setprecision(17);
    const int rows = prismatic ? 7 : !single || weld ? 6 : (revolute || slider || screw) ? 5 : universal ? 4 : spline ? 2 : (actuator || pulley || gear) ? 1 : 3;
    const int samples = screw ? 25 : repeat_rows ? 2 * rows + 3 : trajectory ? 6 : 8;
    for (int sample = 0; sample < samples; ++sample) {
        if (single) {
            sys.SetChTime(sample * 0.125);
            if (sample == rows + 1) {
                a->SetRot({0.5, -0.5, -0.5, -0.5});
                // Rotate both axes together and turn the nut half a turn on its thread.
                if (screw)
                    b->SetRot({0, 0, -1, 0});
                else
                    b->SetRot({0.5, 0.5, 0.5, 0.5});
            }
        }
        if (screw && sample >= 13) {
            // Tilt the moving marker off the thread axis, testing both signs
            // of the inverse cosine and inverse sine branches under load and on release.
            const ChQuaterniond tilt[] = {{0.5, 0.5, 0.5, 0.5}, {0.5, 0.5, 0.5, -0.5},
                                          {0.8, 0.2, 0.4, 0.4}, {-0.8, 0.2, 0.4, 0.4}};
            b->SetRot(a->GetRot() * tilt[(sample - 13) / 3] * nut_mount);
        }
        if (sample == 1)
            b->SetPos({1, -0.125, 0.5});
        sys.Update(gear && sample ? UpdateFlags::UPDATE_ALL_NO_VISUAL : UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> L(rows);
        L.setZero();
        if (screw && sample >= 12) {
            if (sample % 3 == 1)
                L(2) = 2;
            if (sample % 3 == 2)
                L << 2, -3, 5, -7, -4;
        } else if (!sample || (single && sample == rows + 1)) {
            if (actuator || pulley || gear)
                L(0) = -4;
            else if (spline)
                L << -3, 5;
            else
                L.head(3) << 2, -3, 5;
            if (revolute || slider || screw)
                L.tail(2) << -7, -4;
            if (universal)
                L(3) = -7;
            if (prismatic)
                L.tail(4) << -7, -4, 3, 11;
            if (rows == 6)
                L.tail(3) << -7, -4, 3;
        } else if (sample <= rows) {
            L(sample - 1) = 1;
        } else if (repeat_rows && sample < samples - 1) {
            L(sample - rows - 2) = 1;
        }
        if (clearance) {
            // The lower limit at -1000 m never carries load on this cylindrical wall.
            ChVectorDynamic<> limits(4);
            limits << L(0), L(1), 0, L(2);
            sys.StateScatterReactions(limits);
        } else {
            sys.StateScatterReactions(L);
        }
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(sample, db);
        std::cout << sample;
        if (screw)
            std::cout << ',' << lead;
        else
            for (int i = 0; i < rows; ++i)
                std::cout << ',' << L(i);
        if (slider || screw) {
            sys.DescriptorPrepareInject();
            sys.LoadConstraintJacobians();
            ChVectorDynamic<> residual(sys.GetNumCoordsVelLevel());
            residual.setZero();
            sys.LoadResidual_CqL(residual, L, 1.);
            // The slider takes moments at the mass center. The screw takes
            // transverse moments at the nut pivot and a fifth axial force.
            auto axis = a->TransformDirectionLocalToParent(VECT_Z);
            auto u = Vcross(axis, std::abs(axis.x()) < 0.8 ? VECT_X : VECT_Y).GetNormalized();
            auto v = Vcross(axis, u);
            ChVector3d force(residual(6), residual(7), residual(8));
            auto moment = b->TransformDirectionLocalToParent({residual(9), residual(10), residual(11)});
            std::cout << ',' << Vdot(force, u) << ',' << Vdot(force, v);
            if (screw) {
                const auto arm = b->TransformDirectionLocalToParent(nut_arm);
                moment -= Vcross(arm, force);
                // At tilt, the compact axial row also contributes to both transverse
                // moments. Remove its projected-twist derivative before solving for
                // the two pure alignment inputs. Expected wrenches below come only
                // from ChSystem::WriteOutput.
                if (sample >= 13) {
                    const auto q = a->GetRot().GetConjugate() * b->GetRot() * nut_mount.GetConjugate();
                    const auto w = q.e0(), z = q.e3();
                    const ChVector3d grad(w * q.e2() + z * q.e1(), z * q.e2() - w * q.e1(), 0);
                    moment += a->TransformDirectionLocalToParent(grad) *
                              (Vdot(force, axis) * lead / (CH_2PI * (w * w + z * z)));
                }
                std::cout << ',' << Vdot(moment, u) << ',' << Vdot(moment, v) << ',' << Vdot(force, axis);
            } else {
                std::cout << ',' << moment.x() << ',' << moment.y() << ',' << moment.z();
            }
        }
        for (int j = 0; j < (single ? 1 : 2); ++j) {
            const int count = clearance ? 2 : prismatic ? 5 : single ? rows : (j == 0 ? 4 : 2);
            const char* name = weld ? "'weld'" : revolute ? "'hinge'" : spherical ? "'pivot'" :
                               universal ? "'cardan'" : actuator ? "'actuator'" : spline ? "'spline'" :
                               pulley ? "'pulley'" : gear ? "'gear'" : clearance ? "'clearance'" :
                               screw ? "'screw'" : slider ? "'slider'" : prismatic ? "'prismatic'" : single ? "'path'" : (j == 0 ? "'slide'" : "'ball'");
            std::string key;
            while (text >> key && key != "Joint") {}
            if (!(text >> key >> key) || key != name)
                return 1;
            for (int group = 0; group < 3; ++group) {
                if (group < 2) {
                    if (!(text >> key >> key >> key) || key != "1/2:")
                        return 1;
                } else if (!(text >> key) || key != "VIOLATIONS:") {
                    return 1;
                }
                for (int i = 0; i < (group < 2 ? 6 : count); ++i) {
                    if (group < 2 && i == 3 && (!(text >> key) || key != "|"))
                        return 1;
                    double value;
                    if (!(text >> value))
                        return 1;
                    std::cout << ',' << value;
                }
            }
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${mode[@]}" > "$out/cpp.csv"
if [[ ${3:-} == --screw ]]; then
    "$tmp/reference" left >> "$out/cpp.csv"
fi
