#!/usr/bin/env bash
# Usage: bash system-output-compact.sh BUILD OUT
# kind (spherical, revolute, universal), sample, row count, five compact inputs,
# both forces and moments in world axes, five world or scalar gaps. Zero padded.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-compact.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkUniversal.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

template <class Link>
bool run(int kind, int n) {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({-0.5, 0.25, 0});
    b->SetPos({1, -0.25, 0.5});
    a->SetRot({0.5, 0.5, 0.5, 0.5});
    b->SetRot({0.5, -0.5, -0.5, -0.5});
    sys.AddBody(a);
    sys.AddBody(b);
    ChVector3d pivot(0.25, -0.5, 0.125);
    auto link = chrono_types::make_shared<Link>();
    link->Initialize(a, b, ChFramed(pivot));
    link->SetName("compact");
    sys.AddLink(link);
    sys.Setup();
    if (sys.GetNumConstraints() != n)
        return false;
    const int samples = n + (kind == 1 ? 22 : kind == 2 ? 4 : 8);
    for (int sample = 0; sample < samples; ++sample) {
        if (sample == 1) {
            // Turn both bodies about the common pivot. World Z becomes X.
            ChQuaterniond turn(0.5, 0.5, 0.5, 0.5);
            for (auto body : {a, b}) {
                body->SetRot(turn * body->GetRot());
                body->SetPos(pivot + turn.Rotate(body->GetPos() - pivot));
            }
        }
        if (sample == n + 2)
            b->SetPos(b->GetPos() + ChVector3d(0, 0.125, 0));
        // Reverse an oblique separation under the same combined load, then
        // put the offset along the force to check that its moment vanishes.
        if (sample == n + 4)
            b->SetPos({0.875, 0.125, 0.75});
        if (sample == n + 5)
            b->SetPos({0.375, 0.375, 0});
        if (sample == n + 6)
            b->SetPos({0.625, 0.25, 0.75});
        const int tilt = sample - (n + 8);
        if (kind == 1 && tilt >= 0) {
            // Separate turns map the two hinge axes to X and Y, X and Z,
            // then Z and (0.28, 0, -0.96). Finish with opposed axes and reset.
            if (tilt == 0)
                b->SetRot({0.5, 0.5, 0.5, 0.5});
            if (tilt == 4)
                b->SetRot({0.5, -0.5, -0.5, -0.5});
            if (tilt == 8) {
                a->SetRot({0.5, 0.5, 0.5, 0.5});
                b->SetRot({0.8, 0, 0.6, 0});
            }
            if (tilt == 12)
                b->SetRot({-0.5, -0.5, -0.5, 0.5});
            if (tilt == 13)
                b->SetRot({0.5, -0.5, -0.5, -0.5});
        }
        sys.Update(UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> l(n);
        l.setZero();
        if (sample < 2 || sample == n + 4 || sample == n + 5) {
            const double combined[] = {2, -3, 5, -7, 4};
            for (int i = 0; i < n; ++i)
                l(i) = combined[i];
        } else if (sample < n + 2)
            l(sample - 2) = 1;
        else if (sample == n + 2 || sample == n + 6)
            l(kind == 2 ? 2 : 1) = 1;
        if (kind == 1 && tilt >= 0 && tilt < 12) {
            if (tilt % 4 == 0 || tilt % 4 == 1)
                l(3 + tilt % 4) = 1;
            if (tilt % 4 == 2)
                l << 2, -3, 5, -7, 4;
        }
        sys.StateScatterReactions(l);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(sample, db);

        // Project the generalized loads onto the world rows of the compact joints.
        sys.DescriptorPrepareInject();
        sys.LoadConstraintJacobians();
        ChVectorDynamic<> r(sys.GetNumCoordsVelLevel());
        r.setZero();
        sys.LoadResidual_CqL(r, l, 1.);
        std::cout << kind << ',' << sample << ',' << n << ',' << r(0) << ',' << r(1) << ',' << r(2);
        const auto frame = link->GetFrame2Abs();
        ChVector3d compact_tilt;
        if (kind == 1) {
            // The compact solver takes its transverse directions from A.
            const auto z = link->GetFrame1Abs().TransformDirectionLocalToParent(VECT_Z);
            const auto other = frame.TransformDirectionLocalToParent(VECT_Z);
            const auto u = Vcross(z, std::abs(z.x()) < 0.8 ? VECT_X : VECT_Y).GetNormalized();
            auto t = b->TransformDirectionLocalToParent({r(9), r(10), r(11)});
            // At separation keep the pure hinge couple separate from the
            // extra lever of the rotating point rows, absent in the compact solver.
            t -= Vcross(link->GetFrame1Abs().GetPos() - b->GetPos(), ChVector3d(r(6), r(7), r(8)));
            const auto v = Vcross(z, u);
            std::cout << ',' << Vdot(t, u) << ',' << Vdot(t, v);
            // Compact violations are a rotation vector in radians. Check
            // its magnitude against both marker quaternion rows below.
            const auto cross = Vcross(z, other);
            double angle = std::atan2(cross.Length(), Vdot(z, other));
            const auto axis = cross.Length() > 0 ? cross.GetNormalized() : u;
            compact_tilt = {angle * Vdot(axis, u), angle * Vdot(axis, v), 0};
        } else {
            std::cout << ',' << (kind == 2 ? l(3) : 0.) << ",0";
        }

        std::string key;
        while (text >> key && key != "Joint") {}
        if (!(text >> key >> key) || key != "'compact'")
            return false;
        auto print = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        for (int i = 0; i < 2; ++i) {
            double x, y, z;
            if (!(text >> key >> key >> key >> x >> y >> z) || key != "1/2:")
                return false;
            print(link->GetFrame1Abs().TransformDirectionLocalToParent({x, y, z}));
            if (!(text >> key >> x >> y >> z) || key != "|")
                return false;
            print(frame.TransformDirectionLocalToParent({x, y, z}));
        }
        double x, y, z;
        if (!(text >> key >> x >> y >> z) || key != "VIOLATIONS:")
            return false;
        ChVector3d gap(x, y, z);
        print(kind == 2 ? gap : frame.TransformDirectionLocalToParent(gap));
        if (kind == 1 && tilt >= 0) {
            double e1, e2;
            if (!(text >> e1 >> e2) || std::abs(std::hypot(e1, e2) - std::sin(0.5 * compact_tilt.Length())) > 1e-12)
                return false;
            std::cout << ',' << compact_tilt.x() << ',' << compact_tilt.y() << '\n';
            continue;
        }
        for (int i = 3; i < 5; ++i) {
            double gap = 0;
            if (i < n && !(text >> gap))
                return false;
            std::cout << ',' << gap;
        }
        std::cout << '\n';
    }
    return true;
}
int main() {
    std::cout << std::setprecision(17);
    return !(run<ChLinkLockSpherical>(0, 3) && run<ChLinkLockRevolute>(1, 5) && run<ChLinkUniversal>(2, 4));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
