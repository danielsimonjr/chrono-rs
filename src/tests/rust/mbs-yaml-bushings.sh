#!/usr/bin/env bash
# Usage: bash mbs-yaml-bushings.sh BUILD OUT
# HHT step and solver counts followed by pose, velocity and world spin of arm and tip.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include <fstream>
#include <iomanip>
#include <map>

using namespace chrono;
using namespace chrono::parsers;

int main(int, char** argv) {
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
    const std::vector<std::string> cases = {"bushing_lock", "bushing_revolute", "bushing_spherical", "bushing_universal", "fixed_a", "fixed_b"};
    for (int m = 0; m < 2; ++m)
    for (size_t c = 0; c < cases.size(); ++c)
    for (int r = 0; r < 2; ++r) {
        ChParserMbsYAML parser;
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        std::string toggle = m == 1 ? "true" : "false";
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: HHT\n  time_step: " + std::string(r ? "5e-4" : "1e-3") + "\n  max_iterations: 16"
            "\n  rel_tolerance: 1e-6\n  abs_tolerance_states: 1e-9\n  abs_tolerance_multipliers: 1e-7\n"
            "  use_stepsize_control: " + toggle + "\n  use_modified_newton: " + toggle +
            "\nsolver:\n  type: SPARSE_LU\n  max_iterations: 100\n"));
        parser.LoadModelData(YAML::Load(head + texts.at(cases[c])));
        auto sys = parser.CreateSystem();
        parser.Populate(*sys);
        auto it = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys->GetTimestepper());
        for (int step = 1; step <= (r ? 8 : 4); ++step) {
            parser.DoStepDynamics();
            if (!it || it->GetNumTerminated())
                throw std::runtime_error("bushing HHT failed");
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
./reference "$out/mbs-yaml-bushings.csv" "$root/rust/tests/mbs-yaml-bushings.yaml"
awk -F, 'NF != 34 || /nan|inf/ { exit 1 } END { if (NR != 144) exit 1 }' "$out/mbs-yaml-bushings.csv"
