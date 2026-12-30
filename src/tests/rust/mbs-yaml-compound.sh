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
# Cases 5-9 (PSOR), 10-14 (BB) and 15-19 (APGD) use NSC. Exercise each child,
# both contacts, then slide on the centered box with steel or rubber.
for solver in PSOR Barzilai_Borwein APGD; do
    for i in 1 2 3 4 5; do
        d="${solver}-$i"
        mkdir "$d"
        cp "$tests/mbs-yaml-compound.yaml" "$d/scene.yaml"
        sed "s/SMC/NSC/;s/Barzilai_Borwein/$solver/" "$root/data/yaml/mbs/solver_nonstiff.yaml" > "$d/solver.yaml"
        {
            awk -v selected="$i" '
                /- type: cylinder/ { exit }
                selected >= 4 && /mass: 2/ { print "      initial_linear_velocity: [2, 0, 0]" }
                selected == 5 && !changed && /material: steel/ {
                    sub(/material: steel/, "material: rubber"); changed = 1
                }
                { print }
            ' "$tests/mbs-build-compound-model.yaml"
            awk -v selected="$i" '
                /^# probe$/ { ++n; next }
                !n { sub(/friction: 0.5/, "friction: 0.9"); print }
                n == 1 && selected != 2 || n == 2 && (selected == 2 || selected == 3)
            ' "$tests/mbs-yaml-compound-probes.yaml"
        } > "$d/model.yaml"
        cases+=("$PWD/$d/scene.yaml")
    done
done
./reference "$out/mbs-yaml-compound.csv" "${cases[@]}"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 }
         $2 == 1 && $3 != ($1 < 5 ? ($1 >= 3 ? 3 : 1) : ($1 % 5 == 2 ? 2 : 1)) { exit 1 }
         END { if (NR != 2020) exit 1 }' "$out/mbs-yaml-compound.csv"

# Same columns for OBJ contacts. Load a triangle mesh, a convex hull,
# a transformed mesh with a swept radius and a file with two hull groups.
cases=()
for method in SMC NSC; do
    for solver in Barzilai_Borwein PSOR APGD; do
        if [[ $method == SMC && $solver != Barzilai_Borwein ]]; then continue; fi
        for i in 0 1 2 3; do
            d="obj-$method-$solver-$i"
            mkdir -p "$d/shapes"
            cp "$tests/mbs-yaml-compound.yaml" "$d/scene.yaml"
            cp "$tests/mbs-yaml-slab.obj" "$d/shapes/slab.obj"
            cp "$tests/mbs-yaml-hulls.obj" "$d/shapes/groups.obj"
            sed "s/SMC/$method/;s/Barzilai_Borwein/$solver/" "$root/data/yaml/mbs/solver_nonstiff.yaml" > "$d/solver.yaml"
            awk -v i="$i" '
                i == 1 || i == 3 { sub(/type: MESH/, "type: HULL") }
                i == 3 { sub(/slab.obj/, "groups.obj") }
                { print }
                i == 2 && /filename: slab.obj/ {
                    print "            scale: 0.5"
                    print "            location: [0.05, 0.03, 0.049]"
                    print "            orientation: [0.7071067811865476, 0, 0, 0.7071067811865476]"
                    print "            contact_radius: 0.001"
                }
            ' "$tests/mbs-yaml-obj-model.yaml" > "$d/model.yaml"
            cases+=("$PWD/$d/scene.yaml")
        done
    done
done
./reference "$out/mbs-yaml-obj.csv" "${cases[@]}"
awk -F, 'NF != 17 || /nan|inf/ || ($2 == 1 && $3 < 1) { exit 1 }
         END { if (NR != 1616) exit 1 }' "$out/mbs-yaml-obj.csv"

# Same columns. Keep the transverse cylinder for an isolated contact
# and for simultaneous contact with all three children under each solver.
cases=()
for solver in PSOR Barzilai_Borwein APGD; do
    for i in 3 4; do
        d="cylinder-$solver-$i"
        mkdir "$d"
        cp "$i"/{scene,model}.yaml "$d/"
        cp "$solver-$i/solver.yaml" "$d/"
        cases+=("$PWD/$d/scene.yaml")
    done
done
# Reverse just the body declarations to exercise the other GJK argument order.
for i in 3 4; do
    d="reversed-$i"
    mkdir "$d"
    cp "PSOR-$i"/{scene,solver}.yaml "$d/"
    awk '/^    - name: block/ { block = 1 }
         /^    - name: probe/ { block = 0 }
         block { body = body $0 "\n"; next }
         { print }
         END { printf "%s", body }' "$i/model.yaml" > "$d/model.yaml"
    cases+=("$PWD/$d/scene.yaml")
done
# A single sweep exposes the contact ordering before convergence hides it.
for solver in PSOR swapped APGD; do
    d="one-$solver"
    mkdir "$d"
    cp PSOR-3/scene.yaml "$d/"
    sed 's/max_iterations: 100$/max_iterations: 1/' "${solver/swapped/PSOR}-3/solver.yaml" > "$d/solver.yaml"
    if [[ $solver == swapped ]]; then
        awk '/^    - name: probe/ { probe = 1 }
             probe && /- type: sphere/ { ++n }
             n == 1 { first = first $0 "\n"; next }
             { print }
             END { printf "%s", first }' PSOR-3/model.yaml > "$d/model.yaml"
    else
        cp PSOR-3/model.yaml "$d/"
    fi
    cases+=("$PWD/$d/scene.yaml")
done
# One transverse cylinder and one centered sphere. No other child shapes.
for solver in PSOR Barzilai_Borwein APGD; do
    d="single-$solver"
    mkdir "$d"
    cp "$solver-3"/{scene,solver}.yaml "$d/"
    awk '/- type: box/ { skip = 1 }
         /- type: cylinder/ { skip = 0 }
         /^    - name: probe/ { probe = 1 }
         !skip {
            if (probe) {
                sub(/location: \[0, 0, 0\]/, "location: [0, 0, -0.297]")
                sub(/location: \[-1, 0, -0.297\]/, "location: [0, 0, 0]")
            } else {
                sub(/location: \[-1, 0, 0\]/, "location: [0, 0, 0]")
            }
            print
         }' 3/model.yaml > "$d/model.yaml"
    cases+=("$PWD/$d/scene.yaml")
done
./reference "$out/mbs-yaml-binding.csv" "${cases[@]}"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 }
         $2 == 1 && $3 != ($1 >= 11 ? 1 : $1 >= 8 ? 2 : ($1 % 2 ? 3 : 1)) { exit 1 }
         END { if (NR != 1414) exit 1 }' "$out/mbs-yaml-binding.csv"

# Match libstdc++'s first two rehashes and both bucket and declaration
# order effects. The cylinder and offset sphere touch separate fixed bodies.
# More distant probes also register proxies but never touch the compound.
cases=()
for solver in PSOR Barzilai_Borwein APGD; do
    for count in 3 4 13 14 29 30; do
        d="proxies-$solver-$count"
        mkdir "$d"
        cp "$solver-3"/{scene,solver}.yaml "$d/"
        {
            cat 3/model.yaml
            for ((k=2; k<count; ++k)); do
                awk -v i="$k" '
                    /^    - name: probe/ { probe=1 }
                    probe {
                        sub(/name: probe/, "name: " (i == 2 ? "other" : "fixed_" i))
                        sub(/location: \[-1, 0, -0.297\]/, "location: [" (i == 2 ? 1 : 2*i) ", 0, -0.297]")
                        print
                    }' 3/model.yaml
            done
        } | awk -v n="$count" '
            n == 4 { sub(/name: probe/, "name: near"); sub(/name: other/, "name: probe") }
            { print }' > "$d/model.yaml"
        cases+=("$PWD/$d/scene.yaml")
    done
done
./reference "$out/mbs-yaml-proxies.csv" "${cases[@]}"
awk -F, 'NF != 17 || /nan|inf/ || ($2 == 1 && $3 != 2) { exit 1 }
         END { if (NR != 1818) exit 1 }' "$out/mbs-yaml-proxies.csv"
