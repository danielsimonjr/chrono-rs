#!/usr/bin/env bash
# Usage: bash mbs-yaml-bushings.sh BUILD OUT [--qr|--both]
# Generate the 312-row LU reference, or compare both solvers over 396 rows with --both.
# Method (0 full HHT, 1 modified Newton HHT, 2 implicit Euler, 3 projected Euler, 4 linearized Euler).
# Step and solver counts followed by pose, velocity and world spin of arm and tip.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
case "${3:-}" in
    ""|--qr|--both) ;;
    *) echo "Expected --qr, --both or no third argument" >&2; exit 1 ;;
esac
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include <fstream>
#include <iomanip>
#include <map>

using namespace chrono;
using namespace chrono::parsers;

int main(int argc, char** argv) {
    if (argc != 5)
        return 1;
    const std::string solver = argv[3];
    const size_t method_count = std::stoul(argv[4]);
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    std::ifstream file(argv[2]);
    std::string head, line, name;
    std::map<std::string, std::string> texts;
    while (std::getline(file, line)) {
        if (line.rfind("# case ", 0) == 0)
            name = line.substr(7);
        else
            (name.empty() ? head : texts[name]) += line + "\n";
    }
    const std::vector<std::string> cases = {"bushing_lock", "bushing_revolute", "bushing_spherical", "bushing_universal", "fixed_a", "fixed_b", "guided_arm"};
    const std::vector<std::string> methods = {"HHT", "HHT", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "EULER_IMPLICIT_LINEARIZED"};
    // Keep the original 144 HHT rows first. The Euler cases also exercise a nonempty projection.
    for (size_t m = 0; m < method_count; ++m)
    for (size_t c = 0; c < (m < 2 ? 6 : cases.size()); ++c)
    for (int r = 0; r < 2; ++r) {
        ChParserMbsYAML parser;
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        std::string toggle = m == 1 ? "true" : "false";
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: " + methods[m] + "\n  time_step: " + std::string(r ? "5e-4" : "1e-3") + "\n  max_iterations: 16"
            "\n  rel_tolerance: 1e-6\n  abs_tolerance_states: 1e-9\n  abs_tolerance_multipliers: 1e-7\n"
            "  use_stepsize_control: " + toggle + "\n  use_modified_newton: " + toggle +
            "\nsolver:\n  type: " + solver + "\n  max_iterations: 100\n"));
        parser.LoadModelData(YAML::Load(head + texts.at(cases[c])));
        auto sys = parser.CreateSystem();
        parser.Populate(*sys);
        auto it = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys->GetTimestepper());
        for (int step = 1; step <= (r ? 8 : 4); ++step) {
            parser.DoStepDynamics();
            if (!it || it->GetNumTerminated())
                throw std::runtime_error("bushing step failed for " + methods[m]);
            out << c << ',' << m << ',' << r << ',';
            out << step << ',' << sys->GetChTime() << ',' << it->GetNumStepIterations() << ','
                << it->GetNumStepSetupCalls() << ',' << it->GetNumStepSolveCalls();
            for (auto id : {"arm", "tip"}) {
                auto body = parser.FindBodyByName(id);
                const auto& p = body->GetPos();
                const auto& q = body->GetRot();
                const auto& v = body->GetPosDt();
                auto w = body->GetAngVelParent();
                out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ','
                    << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ','
                    << w.x() << ',' << w.y() << ',' << w.z();
            }
            out << '\n';
        }
    }
}
CPP
mbs_yaml_build
generate() {
    local table=$1 solver=$2 methods=$3 rows=$4
    ./reference "$out/$table" "$root/rust/tests/mbs-yaml-bushings.yaml" "$solver" "$methods"
    awk -v rows="$rows" -F, 'NF != 34 || /nan|inf/ { exit 1 } END { if (NR != rows) exit 1 }' "$out/$table"
}
case "${3:-}" in
    "") generate mbs-yaml-bushings.csv SPARSE_LU 4 312 ;;
    --both)
        generate mbs-yaml-bushings-both.csv SPARSE_LU 5 396
        generate mbs-yaml-bushings-qr.csv SPARSE_QR 5 396
        ;;
    --qr) generate mbs-yaml-bushings-qr.csv SPARSE_QR 5 396 ;;
esac
