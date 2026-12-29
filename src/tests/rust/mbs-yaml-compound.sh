#!/usr/bin/env bash
# Usage: bash mbs-yaml-compound.sh BUILD OUT (shared Chrono_core).
# Row: case, step, contacts, time, position, quaternion (scalar first),
# linear and angular velocities in world axes for the free compound body.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include <fstream>
#include <iomanip>
using namespace chrono;
using namespace chrono::parsers;
int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    for (int model = 2; model < argc; model++) {
        ChParserMbsYAML parser(std::string(argv[model]), false);
        auto sys = parser.CreateSystem();
        parser.Populate(*sys);
        auto body = parser.FindBodyByName("block");
        for (int step = 0; step <= 100; ++step) {
            if (step)
                parser.DoStepDynamics();
            auto p = body->GetPos();
            auto q = body->GetRot();
            auto v = body->GetPosDt();
            auto w = body->GetAngVelParent();
            out << model - 2 << ',' << step << ',' << sys->GetNumContacts() << ',' << sys->GetChTime()
                << ',' << p.x() << ',' << p.y() << ',' << p.z()
                << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3()
                << ',' << v.x() << ',' << v.y() << ',' << v.z()
                << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
        }
    }
}
CPP
mbs_yaml_build
tests="$root/rust/tests"
cases=()
for i in 1 2 3 4 5; do
    mkdir "$i"
    cp "$tests/mbs-yaml-compound.yaml" "$i/scene.yaml"
    cp "$root/data/yaml/mbs/solver_nonstiff.yaml" "$i/solver.yaml"
    {
        # Only case 5 uses the softer material on the centered box.
        awk -v selected="$i" 'selected == 5 && !changed && /material: steel/ {
            sub(/material: steel/, "material: rubber"); changed = 1
        } { print }' "$tests/mbs-build-compound-model.yaml"
        awk -v selected="$i" '/^# probe$/ { ++n; next } !n || n == selected || selected >= 4' \
            "$tests/mbs-yaml-compound-probes.yaml"
    } > "$i/model.yaml"
    cases+=("$PWD/$i/scene.yaml")
done
./reference "$out/mbs-yaml-compound.csv" "${cases[@]}"
awk -F, 'NF != 17 || /nan|inf/ || ($2 == 1 && $3 != ($1 >= 3 ? 3 : 1)) { exit 1 }
         END { if (NR != 505) exit 1 }' "$out/mbs-yaml-compound.csv"
