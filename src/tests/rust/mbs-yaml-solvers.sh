#!/usr/bin/env bash
# Usage: bash mbs-yaml-solvers.sh BUILD OUT (shared Chrono_core)
# The solvers PSOR, APGD and BARZILAI_BORWEIN that ChParserMbsYAML::SetSolver configures: each solver block of the list
# `solvers` below with cases of rust/tests/mbs-yaml-kinds-models.yaml, loaded by the real parser, gravity
# (0.5, -1, -9.81) m/s^2, linearized implicit Euler, 20 steps of 1 ms by DoStepDynamics.
# Rows of OUT/mbs-yaml-solvers.csv: solver, case (its position in `cases`), step, body (0 arm, 1 tip), time, center of
# mass position (3), rotation of the centroidal frame (4), velocity of the center (3), angular velocity in world axes
# (3). 17 significant digits. When the solver throws, the rows of the case end with step -1, body -1 and zeros.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include <fstream>
#include <iomanip>
#include <map>

using namespace chrono;
using namespace chrono::parsers;

int main(int, char** argv) {
    const std::vector<std::string> solvers = {
        "  type: PSOR\n",
        "  type: PSOR\n  max_iterations: 7\n  overrelaxation_factor: 0.8\n  sharpness_factor: 0.9\n",
        "  type: APGD\n",
        "  type: APGD\n  max_iterations: 6\n",
        "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n",
        "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  enable_diagonal_preconditioner: false\n",
        "  type: PSOR\n  max_iterations: 7\n  warm_start: true\n",
        "  type: APGD\n  max_iterations: 6\n  warm_start: true\n",
        "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  warm_start: true\n",
    };
    const std::vector<std::string> cases = {"joint_lock", "joint_revolute", "joint_spherical", "distance",
                                            "motor_rotation_speed_revolute", "tsda_linear_spring", "bushing_lock"};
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
    for (size_t s = 0; s < solvers.size(); s++)
        for (size_t c = 0; c < cases.size(); c++) {
            ChParserMbsYAML parser;
            parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
            parser.LoadSolverData(YAML::Load(
                "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  time_step: 1e-3\n"
                "solver:\n" + solvers[s]));
            parser.LoadModelData(YAML::Load(head + texts.at(cases[c])));
            auto sys = parser.CreateSystem();
            parser.Populate(*sys);
            for (int step = 0; step <= 20; step++) {
                try {
                    if (step)
                        parser.DoStepDynamics();
                } catch (const std::runtime_error&) {
                    out << s << ',' << c << ",-1,-1,0,0,0,0,0,0,0,0,0,0,0,0,0,0\n";
                    break;
                }
                for (int b = 0; b < 2; b++) {
                    auto body = parser.FindBodyByName(b ? "tip" : "arm");
                    const auto& p = body->GetPos();
                    const auto& q = body->GetRot();
                    const auto& v = body->GetPosDt();
                    auto w = body->GetAngVelParent();
                    out << s << ',' << c << ',' << step << ',' << b << ',' << sys->GetChTime() << ',' << p.x() << ',' << p.y() << ','
                        << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ','
                        << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
                }
            }
        }
}
CPP
mbs_yaml_build
./reference "$out/mbs-yaml-solvers.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml"
awk -F, 'NF != 18 || /nan|inf/ { exit 1 }' "$out/mbs-yaml-solvers.csv"
