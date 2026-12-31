#!/usr/bin/env bash
# Usage: bash system-output-slide.sh BUILD OUT
# kind (point-line, point-plane, cylindrical, planar, two revolute-prismatic mounts), sample, active count,
# four compact multipliers, forces 1 and 2, torques 1 and 2, four violations.
# Multipliers and violations are padded with trailing zeros.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-slide.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

template <class Link>
bool run(int kind, bool plane, bool tilt) {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({-0.5, 0.25, 0});
    b->SetPos({1, -0.25, 0.5});
    a->SetRot({0.5, 0.5, 0.5, 0.5});
    // Cases 4 and 5 have identical anchors and hinge axes. Only the
    // initial rotation of B around the hinge differs, by half a turn.
    const bool rp = kind >= 4;
    const ChQuaterniond initial(0.5, -0.5, -0.5, -0.5);
    b->SetRot(kind == 5 ? ChQuaterniond(0.5, 0.5, 0.5, -0.5) : initial);
    sys.AddBody(a);
    sys.AddBody(b);
    const auto pivot = rp ? ChVector3d(1.25, -0.25, 0.5) : ChVector3d(0.25, -0.5, 0.125);
    const auto local = b->TransformPointParentToLocal(pivot);
    auto link = chrono_types::make_shared<Link>();
    link->Initialize(b, a, ChFramed(pivot, a->GetRot()));
    link->SetName("slide");
    sys.AddLink(link);
    sys.Setup();
    b->SetRot(initial);  // identical current poses for both mounts

    const int n = (plane ? 1 : 2) + (tilt ? 2 : 0);
    if (sys.GetNumConstraints() != n)
        return false;
    // Repeat each load at two tilts, then unload with the axes opposed.
    const int last = (tilt ? 4 : 2) * (n + 1);
    for (int sample = 0; sample <= last; ++sample) {
        if (sample == 1)
            b->SetPos({1, -0.125, 0.5});
        if (sample == n + 1) {
            // Rotate the guide and spin the moving marker half a turn about guide Z.
            a->SetRot({0.5, -0.5, -0.5, -0.5});
            b->SetRot({0, 0, -1, 0});
        }
        if (sample == 2 * n + 2)
            b->SetRot({0.5, 0.5, 0.5, 0.5});  // unload with a finite tilt
        if (sample == 3 * n + 3)
            b->SetRot({0.5, -0.5, 0.5, 0.5});
        if (sample == 4 * n + 4)
            b->SetRot({0, 1, 0, 0});
        sys.Update(UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> l(n);
        l.setZero();
        const int phase = sample % (n + 1);
        if (phase)
            l(phase - 1) = 1.;
        else if (sample != 2 * n + 2 && sample != last) {
            const double combined[] = {2, -3, 5, -7};
            for (int i = 0; i < n; ++i)
                l(i) = combined[i];
        }
        sys.StateScatterReactions(l);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(sample, db);

        // Express C++ generalized loads in the compact solver's row basis.
        sys.DescriptorPrepareInject();
        sys.LoadConstraintJacobians();
        ChVectorDynamic<> residual(sys.GetNumCoordsVelLevel());
        residual.setZero();
        sys.LoadResidual_CqL(residual, l, 1.);
        const auto axis = a->TransformDirectionLocalToParent(kind == 0 || rp ? VECT_X : VECT_Z);
        const auto u = Vcross(axis, std::abs(axis.x()) < 0.8 ? VECT_X : VECT_Y).GetNormalized();
        const auto v = Vcross(axis, u);
        ChVector3d f(residual(6), residual(7), residual(8));
        auto t = b->TransformDirectionLocalToParent({residual(9), residual(10), residual(11)});
        t -= Vcross(b->TransformDirectionLocalToParent(local), f);
        std::cout << kind << ',' << sample << ',' << n;
        if (plane)
            std::cout << ',' << Vdot(f, axis);
        else
            std::cout << ',' << Vdot(f, u) << ',' << Vdot(f, v);
        if (tilt) {
            // A revolute-prismatic joint slides along X but turns about Z.
            const auto z = a->TransformDirectionLocalToParent(VECT_Z);
            const auto h = Vcross(z, std::abs(z.x()) < 0.8 ? VECT_X : VECT_Y).GetNormalized();
            std::cout << ',' << Vdot(t, h) << ',' << Vdot(t, Vcross(z, h));
        }
        for (int i = n; i < 4; ++i)
            std::cout << ",0";

        std::string key;
        while (text >> key && key != "Joint") {}
        if (!(text >> key >> key) || key != "'slide'")
            return false;
        for (int group = 0; group < 3; ++group) {
            if (group < 2) {
                if (!(text >> key >> key >> key) || key != "1/2:")
                    return false;
            } else if (!(text >> key) || key != "VIOLATIONS:") {
                return false;
            }
            for (int i = 0; i < (group < 2 ? 6 : n); ++i) {
                if (group < 2 && i == 3 && (!(text >> key) || key != "|"))
                    return false;
                double value;
                if (!(text >> value))
                    return false;
                std::cout << ',' << value;
            }
        }
        for (int i = n; i < 4; ++i)
            std::cout << ",0";
        std::cout << '\n';
    }
    return true;
}
int main() {
    std::cout << std::setprecision(17);
    return !(run<ChLinkLockPointLine>(0, false, false) && run<ChLinkLockPointPlane>(1, true, false) &&
             run<ChLinkLockCylindrical>(2, false, true) && run<ChLinkLockPlanar>(3, true, true) &&
             run<ChLinkLockRevolutePrismatic>(4, false, true) && run<ChLinkLockRevolutePrismatic>(5, false, true));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
