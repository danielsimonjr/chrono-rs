#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Full-order ChElementBeamEuler branch of utest_MOD_slewing_beam.
# Keep all 40 elements. Use 10 ms steps for the regular replay and
# --original for the slower 2 ms grid with Chrono's default Newton settings.
case "${3:-}" in
    "") original=0 ;;
    --original) original=1 ;;
    *) echo "usage: $0 BUILD OUT [--original]" >&2; exit 1 ;;
esac
# Rows are time, axial / in-plane / out-of-plane displacement, angle
# relative to the root, and torque reported by the hub motor.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
testfile="$root/src/tests/unit_tests/modal/utest_MOD_slewing_beam.cpp"
sed -n '
/^#include <algorithm>/,/^#include "chrono\/timestepper\/ChTimestepperHHT.h"/ {
 /ChGeneralizedEigenSolver\|ChModalAnalysis\|ChFfrf/!p
}
/^using namespace chrono;/,/^std::shared_ptr<ChNodeFEAxyzrot> MakeNode/ {
 /MakeNode\|chrono::modal/!p
}
/^void Fix(/,/^}/p
' "$testfile" > "$tmp/slew.cpp"
if (( !original )); then
    sed -i 's/kStep = 0.002/kStep = 0.01/' "$tmp/slew.cpp"
fi
echo '}' >> "$tmp/slew.cpp"
echo 'int main() {' >> "$tmp/slew.cpp"
sed -n '
/^Channels Simulate(/,/^    std::vector<std::shared_ptr<ChCmsAssembly>>/ {
 /Channels Simulate\|ChCmsAssembly/!p
}
/^    if (model == Model::FULL_FE)/,/^    } else {/ {
 /if (model\|} else/!p
}
/^    Fix(sys, root, hub, 0);/p
/^    sys.ComputeCollisions();/p
' "$testfile" >> "$tmp/slew.cpp"
if (( !original )); then
    echo '    hht->SetMaxIters(20);' >> "$tmp/slew.cpp"
    echo '    hht->SetAbsTolerances(1e-7);' >> "$tmp/slew.cpp"
fi
cat >> "$tmp/slew.cpp" <<'CPP'
    if (sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION) != AssemblyAnalysis::ExitFlag::SUCCESS)
        return 1;
    std::cout << std::setprecision(17);
    for (int n = 0; n <= int(std::lround(kDuration/kStep)); ++n) {
        if (n && !sys.DoStepDynamics(kStep))
            return 2;
        const auto relative = root->TransformParentToLocal(tip->Frame());
        const auto& p = relative.GetPos();
        std::cout << n*kStep << ',' << p.x()-kLength << ',' << p.y() << ',' << p.z() << ','
                  << relative.GetRot().GetRotVec().z() << ',' << motor->GetMotorTorque() << std::endl;
    }
    return hht->GetNumTerminated() ? 3 : 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/slew.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/slew"
"$tmp/slew" > "$out/cpp.csv"
