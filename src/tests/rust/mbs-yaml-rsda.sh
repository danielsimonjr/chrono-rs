#!/usr/bin/env bash
# Usage: bash mbs-yaml-rsda.sh BUILD OUT (shared Chrono_core).
# Tabulated RSDA histories from ChParserMbsYAML with direct and projected solvers.
# Columns: solver, method, curve, refinement, step (-1 on exception, -2 on
# termination), time, three stepper counts, two body states, five gaps and five
# multipliers of the revolute joint, then RSDA torque, angle and rate.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include "chrono/physics/ChLinkRSDA.h"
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
    const std::vector<std::string> solvers = {"SPARSE_LU", "PSOR"};
    const std::vector<std::string> methods = {"EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "HHT", "HHT", "EULER_IMPLICIT"};
    const std::vector<std::string> cases = {"rsda_nonlinear_spring", "rsda_nonlinear_damper", "rsda_nonlinear_spring_damper"};
    for (size_t s = 0; s < solvers.size(); ++s)
    for (size_t m = 0; m < methods.size(); ++m)
    for (size_t c = 0; c < cases.size(); ++c)
    for (int r = 0; r < 2; ++r) {
        ChParserMbsYAML parser;
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        std::string toggle = m == 3 ? "true" : "false";
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: " + methods[m] +
            "\n  time_step: " + (r ? "5e-4" : "1e-3") + "\n  max_iterations: " + (m == 4 ? "1" : "16") +
            "\n  rel_tolerance: 1e-6\n  abs_tolerance_states: 1e-9\n  abs_tolerance_multipliers: 1e-7\n"
            "  use_stepsize_control: " + toggle + "\n  use_modified_newton: " + toggle +
            "\nsolver:\n  type: " + solvers[s] + "\n  max_iterations: 100\n"));
        parser.LoadModelData(YAML::Load(head + texts.at(cases[c])));
        auto sys = parser.CreateSystem();
        parser.Populate(*sys);
        auto link = sys->GetLinks().at(0);
        auto rsda = std::dynamic_pointer_cast<ChLinkRSDA>(sys->GetLinks().at(1));
        if (!rsda)
            throw std::runtime_error("missing RSDA");
        auto it = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys->GetTimestepper());
        for (int step = 1; step <= (r ? 8 : 4); ++step) {
            out << s << ',' << m << ',' << c << ',' << r << ',';
            bool threw = false;
            try {
                parser.DoStepDynamics();
            } catch (const std::runtime_error&) {
                threw = true;
            }
            if (threw || (it && it->GetNumTerminated())) {
                out << (threw ? -1 : -2);
                for (int i = 0; i < 43; ++i)
                    out << ",0";
                out << '\n';
                break;
            }
            out << step << ',' << sys->GetChTime() << ',' << (it ? it->GetNumStepIterations() : 0) << ','
                << (it ? it->GetNumStepSetupCalls() : 0) << ',' << (it ? it->GetNumStepSolveCalls() : 0);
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
            auto gaps = link->GetConstraintViolation();
            ChVectorDynamic<> reactions(sys->GetNumConstraints());
            sys->StateGatherReactions(reactions);
            if (gaps.size() != reactions.size() || gaps.size() != 5)
                throw std::runtime_error("unexpected constraint layout");
            for (int j = 0; j < 5; ++j)
                out << ',' << gaps(j);
            for (int j = 0; j < 5; ++j)
                out << ',' << reactions(j);
            out << ',' << rsda->GetTorque() << ',' << rsda->GetAngle() << ',' << rsda->GetVelocity() << '\n';
        }
    }
}
CPP
mbs_yaml_build
./reference "$out/mbs-yaml-rsda.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml"
awk -F, 'NF != 48 || /nan|inf/ { exit 1 }' "$out/mbs-yaml-rsda.csv"
