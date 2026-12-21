#!/usr/bin/env bash
# Usage: bash euler-beam.sh BUILD OUT (shared Chrono_core with FEA).
# Each row is case, step, time, then four nodes (p,q,v,w_local),
# and three elements with end forces in world and torques in material axes.
# The offset and Rayleigh variants also append root force (world) and torque (node-local)
# on the beam from ChLinkMateFix to ground.
# Sections: case, step, element, eta, local displacement and rotation,
# world point and quaternion, local elastic force and moment.
# Tangent comparisons repeat the Rayleigh case, appending the middle
# member's 12x12 row-major M + dt R + dt^2 K for the next step.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/euler.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChLoadsBeam.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;

int main(int argc, char** argv) {
    if (argc!=5) return 1;
    std::ofstream advanced(argv[1]), transverse(argv[2]), sections(argv[3]), tangent(argv[4]);
    sections << std::setprecision(17);
    if (!advanced || !transverse || !sections || !tangent) return 1;
    for (int trial=0; trial<=8; ++trial) {
        auto& out = trial>=5 ? tangent : trial<2 ? std::cout : (trial==4 ? transverse : advanced);
        out << std::setprecision(17);
        auto xyz = [&](const ChVector3d& p) {
            out << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        ChSystemSMC sys;
        sys.SetNumThreads(1, 1, 1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        auto mesh = std::make_shared<ChMesh>();
        std::shared_ptr<ChBeamSectionEuler> section;
        if (trial >= 4) {
            const double mu=1.125, y=.007, z=-.004;
            auto rayleigh = std::make_shared<ChBeamSectionRayleighAdvancedGeneric>(
                18000.,1.2,1.35,2.5,.37,.004,-.007,-.01,.003,mu,
                .0001+mu*z*z,.00015+mu*y*y,-.00003+mu*y*z,y,z);
            rayleigh->SetArtificialJyyJzzFactor(0.);
            section=rayleigh;
        } else if (trial == 3) {
            auto generic = std::make_shared<ChBeamSectionEulerAdvancedGeneric>();
            generic->SetAxialRigidity(18000.);
            generic->SetBendingRigidityY(1.35);
            generic->SetBendingRigidityZ(2.5);
            generic->SetTorsionRigidityX(1.2);
            generic->SetSectionRotation(.37);
            generic->SetCentroidY(.004);
            generic->SetCentroidZ(-.007);
            generic->SetShearCenterY(-.01);
            generic->SetShearCenterZ(.003);
            generic->SetMassPerUnitLength(1.125);
            generic->SetCenterOfMass(.007, -.004);
            generic->SetInertiaJxxPerUnitLengthInMassReference(.00025);
            section = generic;
        } else {
            std::shared_ptr<ChBeamSectionEulerSimple> simple;
            if (trial == 2) {
                auto offset = std::make_shared<ChBeamSectionEulerAdvanced>();
                offset->SetSectionRotation(.37);
                offset->SetCentroid(.004,-.007);
                offset->SetShearCenter(-.01,.003);
                simple = offset;
            } else {
                simple = std::make_shared<ChBeamSectionEulerSimple>();
            }
            if (trial)
                simple->SetAsRectangularSection(.04, .025);
            else
                simple->SetAsCircularSection(.035);
            simple->SetDensity(1000.);
            simple->SetYoungModulus(2e7);
            simple->SetShearModulus(8e6);
            section = simple;
        }
        section->SetRayleighDamping(trial ? .004 : 0., trial ? .5 : 0.);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 3, VNULL,
                          trial ? ChVector3d(.5,.25,-.25) : ChVector3d(.75,0,0),
                          trial ? VECT_Z : VECT_Y);
        auto& nodes = builder.GetLastBeamNodes();
        if (trial<2) nodes.front()->SetFixed(true);
        sys.Add(mesh);
        auto clamp = std::make_shared<ChLinkMateFix>();
        if (trial>=2) {
            auto ground = std::make_shared<ChBody>();
            ground->SetFixed(true);
            sys.Add(ground);
            clamp->Initialize(nodes.front(),ground);
            sys.Add(clamp);
        }
        if (trial>=5) {
            int index=0;
            for (auto& e : builder.GetLastBeamElements()) {
                // The last case mixes all three settings in the same assembly.
                int mode=trial==8 ? 5+index : trial;
                e->SetDisableCorotate(mode==5);
                e->SetUseGeometricStiffness(mode!=6);
                e->SetForceSymmetricStiffness(mode==6);
                e->use_numerical_diff_for_KR=(mode==7);
                ++index;
            }
        }
        if (trial>=4) {
            auto loads=std::make_shared<ChLoadContainer>();
            auto point=std::make_shared<ChLoadBeamWrench>(builder.GetLastBeamElements()[1]);
            point->GetLoader()->SetApplication(-.375);
            point->GetLoader()->SetForce({-.75,.5,-1.25});
            point->GetLoader()->SetTorque({.125,.25,-.0625});
            loads->Add(point);
            auto line=std::make_shared<ChLoadBeamWrenchDistributed>(builder.GetLastBeamElements()[2]);
            line->GetLoader()->SetForcePerUnit({2.,-4.,.5});
            line->GetLoader()->SetTorquePerUnit({-.25,.375,.125});
            loads->Add(line);
            sys.Add(loads);
        }
        for (int step=0; step<=96; ++step) {
            if (!step) {
                sys.Setup();
                sys.Update();
            } else {
                nodes.back()->SetForce(step<=48 ? ChVector3d(1,2,-1) : ChVector3d(-2,-1,.25));
                nodes.back()->SetTorque(step<=48 ? ChVector3d(.2,-.05,.125) : ChVector3d(-.125,.25,0));
                sys.DoStepDynamics(1./512);
            }
            if (step != 1 && step != 49 && step % 8) continue;
            out << trial << ',' << step << ',' << sys.GetChTime();
            for (auto& n : nodes) {
                xyz(n->GetPos());
                auto q=n->GetRot();
                out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                xyz(n->GetPosDt());
                xyz(n->GetAngVelLocal());
            }
            int index=0;
            for (auto& element : builder.GetLastBeamElements()) {
                if (trial<=4 && step%48==0) {
                    for (double eta : {-1.,-.375,0.,.65,1.}) {
                        ChVector3d u,r,p,force,moment;
                        ChQuaternion<> q;
                        element->EvaluateSectionDisplacement(eta,u,r);
                        element->EvaluateSectionFrame(eta,p,q);
                        element->EvaluateSectionForceTorque(eta,force,moment);
                        sections << trial << ',' << step << ',' << index << ',' << eta;
                        auto vec = [&](ChVector3d a){ sections << ',' << a.x() << ',' << a.y() << ',' << a.z(); };
                        vec(u); vec(r); vec(p);
                        sections << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                        vec(force); vec(moment);
                        sections << '\n';
                    }
                }
                ++index;
                ChVectorDynamic<> f(12);
                element->ComputeInternalForces(f);
                for (int i=0; i<12; ++i) out << ',' << f(i);
            }
            if (trial>=2) {
                auto wrench=clamp->GetReaction1();
                xyz(nodes.front()->GetRot().Rotate(wrench.force));
                xyz(wrench.torque);
            }
            if (trial>=5) {
                ChMatrixDynamic<> H(12,12);
                constexpr double dt=1./512;
                builder.GetLastBeamElements()[1]->ComputeKRMmatricesGlobal(H,dt*dt,dt,1.);
                for (int i=0;i<12;++i) for (int j=0;j<12;++j) out << ',' << H(i,j);
            }
            out << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/euler-beam-offset.csv" "$out/euler-beam-rayleigh.csv" "$out/euler-beam-sections.csv" "$out/euler-beam-tangent.csv" > "$out/euler-beam.csv"
awk -F, 'NF!=91 || /nan|inf/ {exit 1} END {if (NR!=30) exit 1}' "$out/euler-beam.csv"
awk -F, 'NF!=97 || /nan|inf/ {exit 1} END {if (NR!=30) exit 1}' "$out/euler-beam-offset.csv"
awk -F, 'NF!=97 || /nan|inf/ {exit 1} END {if (NR!=15) exit 1}' "$out/euler-beam-rayleigh.csv"
awk -F, 'NF!=23 || /nan|inf/ {exit 1} END {if (NR!=225) exit 1}' "$out/euler-beam-sections.csv"
awk -F, 'NF!=241 || /nan|inf/ {exit 1} END {if (NR!=60) exit 1}' "$out/euler-beam-tangent.csv"
