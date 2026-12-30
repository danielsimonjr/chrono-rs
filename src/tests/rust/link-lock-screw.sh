#!/usr/bin/env bash
# Usage: bash link-lock-screw.sh BUILD OUT
# Body 1 moves on world Z. Body 2 is fixed. Both marker frames start at the origin.
# cpp.csv has the sample, signed lead, angle, speed, acceleration and offsets in
# axial position, speed and acceleration. Each of the five rows then contributes
# C, C_dt, C_dtdt, Ct, Qc, Cq1[7], Cq2[7], Cqw1[6] and Cqw2[6].
# loads.csv has the sample, ratio, initial marker frame, body poses 1 and 2
# (each XYZ then WXYZ), five multipliers, both local wrenches and Cq^T L.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-lock-screw.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLockScrew.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
using namespace chrono;


void Emit(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void Emit(const ChFramed& frame) {
    Emit(frame.GetPos());
    const auto& q = frame.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

void EmitLoads() {
    int sample = 0;
    for (double tau : {0.1, -0.1}) {
        for (bool offset : {false, true}) {
            ChSystemNSC sys;
            auto a = chrono_types::make_shared<ChBody>();
            auto b = chrono_types::make_shared<ChBody>();
            sys.AddBody(a);
            sys.AddBody(b);
            auto joint = chrono_types::make_shared<ChLinkLockScrew>();
            joint->SetTransmissionRatio(tau);
            const ChFramed marker = offset ? ChFramed({0.2, -0.3, 0.4}, QuatFromAngleY(0.7)) : ChFramed();
            joint->Initialize(a, b, marker);
            sys.AddLink(joint);
            sys.Setup();
            const ChFramed guide(VNULL, offset ? QuatFromAngleX(-0.4) : QUNIT);
            b->SetRot(guide.GetRot());
            for (double angle : {0., 0.8, 2.2, -2.2, 5.5}) {
                ChFramed relative({0., 0., tau * angle}, QuatFromAngleZ(angle));
                if (offset) {
                    relative.SetPos({0.03, -0.04, tau * angle});
                    relative.SetRot(relative.GetRot() * QuatFromAngleX(0.06));
                }
                const ChFramed pose = guide * marker * relative * marker.GetInverse();
                a->SetPos(pose.GetPos());
                a->SetRot(pose.GetRot());
                sys.Update(0., UpdateFlags::UPDATE_ALL);
                sys.DescriptorPrepareInject();
                sys.LoadConstraintJacobians();
                for (int load = 0; load < 3; ++load) {
                    ChVectorDynamic<> lambda(5), residual(12);
                    lambda.setZero();
                    if (load == 0)
                        lambda(2) = 20;
                    if (load == 1)
                        lambda << 3, -4, -12, 5, -6;
                    residual.setZero();
                    sys.LoadResidual_CqL(residual, lambda, 1.);
                    sys.StateScatterReactions(lambda);
                    std::cout << sample++ << ',' << tau;
                    Emit(marker);
                    Emit(pose);
                    Emit(guide);
                    for (int i = 0; i < 5; ++i)
                        std::cout << ',' << lambda(i);
                    for (const auto& wrench : {joint->GetReaction1(), joint->GetReaction2()}) {
                        Emit(wrench.force);
                        Emit(wrench.torque);
                    }
                    for (int i = 0; i < 12; ++i)
                        std::cout << ',' << residual(i);
                    std::cout << '\n';
                }
            }
        }
    }
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    if (argc > 1) {
        EmitLoads();
        return 0;
    }
    int sample = 0;
    for (double lead : {0.2 * CH_PI, -0.4}) {
        ChSystemNSC sys;
        auto guide = chrono_types::make_shared<ChBody>();
        auto screw = chrono_types::make_shared<ChBody>();
        guide->SetFixed(true);
        sys.AddBody(guide);
        sys.AddBody(screw);
        auto link = chrono_types::make_shared<ChLinkLockScrew>();
        link->SetThread(lead);
        link->Initialize(screw, guide, ChFramed());
        sys.AddLink(link);
        sys.Setup();
        double tau = lead / CH_2PI;
        struct Motion {
            double speed, alpha, dz, dv, da;
        };
        const Motion motions[] = {{0, 0, 0, 0, 0}, {1, 0, 0, 0, 0}, {-1, 0, 0, 0, 0},
                                  {3, 0, 0, 0, 0}, {2, -0.75, 0, 0, 0}, {-2, 0.5, 0.01, -0.025, 0.125}};
        for (double theta : {0., 0.8, -0.8, 1.56, 1.58, 2.2, -2.2, 5.5, -7.1}) {
            for (auto m : motions) {
                screw->SetPos({0, 0, tau * theta + m.dz});
                screw->SetPosDt({0, 0, tau * m.speed + m.dv});
                screw->SetPosDt2({0, 0, tau * m.alpha + m.da});
                screw->SetRot(QuatFromAngleZ(theta));
                screw->SetAngVelLocal({0, 0, m.speed});
                screw->SetAngAccLocal({0, 0, m.alpha});
                sys.Update(0., UpdateFlags::UPDATE_ALL);
                std::cout << sample++ << ',' << lead << ',' << theta << ',' << m.speed << ',' << m.alpha << ',' << m.dz << ',' << m.dv << ',' << m.da;
                const auto c = link->GetConstraintViolation();
                if (c.size() != 5)
                    return 1;
                auto emit = [](const auto& row) {
                    for (int i = 0; i < row.size(); ++i)
                        std::cout << ',' << row(i);
                };
                for (int k = 0; k < 5; ++k) {
                    std::cout << ',' << c(k) << ',' << link->GetConstraintViolationDt()(k) << ',' << link->GetConstraintViolationDt2()(k)
                              << ',' << link->GetCt()(k) << ',' << link->GetQc()(k);
                    emit(link->GetCq1().row(k));
                    emit(link->GetCq2().row(k));
                    emit(link->GetCqw1().row(k));
                    emit(link->GetCqw2().row(k));
                }
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
awk -F, 'NF != 163 || /nan|inf/ {exit 1} END {if (NR != 108) exit 1}' "$out/cpp.csv"
"$tmp/reference" loads > "$out/loads.csv"
awk -F, 'NF != 52 || /nan|inf/ {exit 1} END {if (NR != 60) exit 1}' "$out/loads.csv"
