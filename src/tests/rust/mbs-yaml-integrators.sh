#!/usr/bin/env bash
# Usage: bash mbs-yaml-integrators.sh BUILD OUT (shared Chrono_core).
# Reference for #554. Rows are solver, method, case, refinement, step, time,
# iteration/setup/solve counts, followed by both bodies (p,q,v,w_world),
# row count, constraint violations and multipliers (both padded to six).
# Additional joint wrenches for prismatic and universal joints are grouped by
# solver, method, case, refinement and step, then force and torque on body 1
# and on body 2 in their respective link frames.
# A step of -1 indicates the parser/stepper threw, -2 exhausted Newton iterations.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <map>

using namespace chrono;
using namespace chrono::parsers;

// #582: sample at the accepted start time and reverse at the 2 ms
// boundary. Elapsed time includes Advance(dt) before GetActuation().
struct Drive : ChMotorController, ChLoadController {
    double start = -1, elapsed = 0;
    int calls = 0;
    void Initialize(const ChParserMbsYAML&, int) override {}
    void Synchronize(double time) override { start = time; }
    void Advance(double dt) override {
        ++calls;
        elapsed += dt;
    }
    double GetActuation() const override { return (start < 0.002 ? 0.25 : -0.3) + 30 * elapsed; }
    ChVector3d GetLoad() const override {
        double x = GetActuation();
        return {x, -2 * x, 3 * x};
    }
};

int main(int argc, char** argv) {
    const bool warm_hht = argc == 5 && std::string(argv[4]) == "--warm-hht";
    const bool linearized_bicgstab = argc == 5 && std::string(argv[4]) == "--linearized-bicgstab";
    const bool projected_gmres = argc == 5 && std::string(argv[4]) == "--projected-gmres";
    const bool warm_gmres = argc == 5 && std::string(argv[4]) == "--linearized-gmres-warm";
    const bool linearized_gmres = warm_gmres || (argc == 5 && std::string(argv[4]) == "--linearized-gmres");
    const bool implicit_gmres = argc == 5 && std::string(argv[4]) == "--implicit-gmres";
    const bool gmres = projected_gmres || linearized_gmres || implicit_gmres;
    const bool projected_warm_minres = argc == 5 && std::string(argv[4]) == "--projected-minres-warm";
    const bool linearized_warm_minres = argc == 5 && std::string(argv[4]) == "--linearized-minres-warm";
    const bool warm_minres = projected_warm_minres || linearized_warm_minres;
    const bool linearized_minres = linearized_warm_minres || (argc == 5 && std::string(argv[4]) == "--linearized-minres");
    const bool projected_minres = projected_warm_minres || (argc == 5 && std::string(argv[4]) == "--projected-minres");
    const bool implicit_minres = argc == 5 && std::string(argv[4]) == "--implicit-minres";
    const bool minres = projected_minres || linearized_minres || implicit_minres;
    const bool projected_bb = argc == 5 && std::string(argv[4]) == "--projected-bb";
    const bool hht_bb = argc == 5 && std::string(argv[4]) == "--hht-bb";
    const bool bb = projected_bb || hht_bb || (argc == 5 && std::string(argv[4]) == "--implicit-bb");
    const bool projected_apgd = argc == 5 && std::string(argv[4]) == "--projected-apgd";
    const bool hht_apgd = argc == 5 && std::string(argv[4]) == "--hht-apgd";
    const bool apgd = projected_apgd || hht_apgd || (argc == 5 && std::string(argv[4]) == "--apgd");
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    std::ofstream wrenches(argv[3]);
    wrenches << std::setprecision(17);
    std::ifstream file(argv[2]);
    std::string head, line, name;
    std::map<std::string, std::string> texts;
    while (std::getline(file, line)) {
        if (line.rfind("# case ", 0) == 0)
            name = line.substr(7);
        else
            (name.empty() ? head : texts[name]) += line + "\n";
    }
    // Also check the ramp without the repeat operator.
    for (auto prefix : {std::string("motor_rotation_force_"), std::string("motor_linear_force_"),
                        std::string("motor_rotation_speed_"), std::string("motor_linear_speed_")}) {
        const auto& repeated = texts.at(prefix + "repeat");
        texts[prefix + "ramp"] = repeated.substr(0, repeated.find("        repeat:"));
    }
    struct Solver {
        std::string name;
        int iterations;
        bool warm;
        bool diagonal = true;
    };
    const std::vector<Solver> solvers = {{"SPARSE_LU", 100, false}, {"PSOR", 100, false}, {"PSOR", 15, true},
                                         {"PSOR", 5, true}, {"SPARSE_QR", 100, false}, {"APGD", 100, false},
                                         {"APGD", 100, true}, {"APGD", 15, false}, {"APGD", 15, true},
                                         {"BARZILAI_BORWEIN", 100, false}, {"BARZILAI_BORWEIN", 15, false},
                                         {"BARZILAI_BORWEIN", 15, true}, {"BARZILAI_BORWEIN", 15, true, false},
                                         {"MINRES", 100, false}, {"MINRES", 8, false},
                                         {"MINRES", 100, false, false}, {"MINRES", 100, false},
                                         {"GMRES", 100, false}, {"GMRES", 8, false},
                                         {"GMRES", 100, false, false}, {"GMRES", 100, false},
                                         {"GMRES", 7, false}, {"GMRES", 9, false}, {"GMRES", 10, false},
                                         {"BICGSTAB", 100, false}, {"BICGSTAB", 100, false, false},
                                         {"BICGSTAB", 100, false}, {"BICGSTAB", 1, false},
                                         {"MINRES", 100, true}, {"MINRES", 8, true},
                                         {"MINRES", 100, true, false}, {"MINRES", 100, true},
                                         {"GMRES", 100, true}, {"GMRES", 8, true},
                                         {"GMRES", 100, true, false}, {"GMRES", 100, true},
                                         {"GMRES", 7, true}, {"GMRES", 9, true}, {"GMRES", 10, true}};
    const std::vector<std::string> methods = {"EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT",
                                               "EULER_IMPLICIT_PROJECTED", "HHT", "HHT", "EULER_IMPLICIT"};
    const std::vector<std::string> cases = {"joint_lock", "motor_rotation_force_constant", "motor_rotation_force_sine", "motor_linear_force_sine",
                                            "motor_rotation_force_controller", "motor_linear_force_controller",
                                            "controller_force_true", "controller_force_false",
                                            "controller_torque_true", "controller_torque_false",
                                            "joint_point_line", "joint_point_plane", "joint_cylindrical",
                                            "joint_prismatic", "joint_universal",
                                            "motor_rotation_force_polynomial", "motor_linear_force_polynomial",
                                            "motor_rotation_force_data", "motor_linear_force_data",
                                            "motor_rotation_force_repeat", "motor_linear_force_repeat",
                                            "motor_rotation_force_ramp", "motor_linear_force_ramp",
                                            "motor_linear_position_constant", "motor_rotation_position_constant",
                                            "motor_linear_position_sine",
                                            "motor_linear_speed_constant", "motor_rotation_speed_constant",
                                            "motor_linear_speed_sine", "motor_rotation_speed_sine",
                                            "motor_rotation_position_sine",
                                            "motor_linear_speed_controller", "motor_rotation_speed_controller",
                                            "motor_linear_speed_polynomial", "motor_rotation_speed_polynomial",
                                            "motor_linear_speed_data", "motor_rotation_speed_data",
                                            "motor_linear_speed_repeat", "motor_rotation_speed_repeat",
                                            "motor_linear_speed_ramp", "motor_rotation_speed_ramp",
                                            "motor_linear_position_polynomial", "motor_rotation_position_polynomial",
                                            "motor_linear_position_data", "motor_rotation_position_data",
                                            "motor_linear_position_repeat", "motor_rotation_position_repeat",
                                            "motor_linear_position_prismatic", "motor_rotation_position_revolute",
                                            "motor_linear_position_controller", "motor_rotation_position_controller"};
    const std::vector<int> rows = {6, 5, 5, 5, 5, 5, 6, 6, 6, 6, 2, 1, 4, 5, 4, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6};
    for (size_t s = 0; s < solvers.size(); ++s)
    for (size_t m = 0; m < methods.size(); ++m)
    for (size_t c = 0; c < cases.size(); ++c)
    for (int r = 0; r < 2; ++r) {
        // #582: 15 warm PSOR sweeps converge for both Euler variants.
        // At five warm sweeps the Newton outcome depends on the joint.
        const auto& solver = solvers[s];
        if (apgd != (solver.name == "APGD") || bb != (solver.name == "BARZILAI_BORWEIN"))
            continue;
        if (minres != (solver.name == "MINRES") || gmres != (solver.name == "GMRES"))
            continue;
        if ((minres && solver.warm != warm_minres) || (gmres && solver.warm != warm_gmres))
            continue;
        if (linearized_bicgstab != (solver.name == "BICGSTAB"))
            continue;
        if (linearized_bicgstab || linearized_minres || linearized_gmres) {
            if (m != 0)
                continue;
        } else if (projected_minres || projected_gmres) {
            if (m != 2)
                continue;
        } else if (implicit_minres || implicit_gmres) {
            if (m != 1)
                continue;
        } else if (bb) {
            if (hht_bb ? (m != 3 && m != 4) : m != (projected_bb ? 2 : 1))
                continue;
        } else if (apgd) {
            if (hht_apgd ? (m != 3 && m != 4) : m != (projected_apgd ? 2 : 1))
                continue;
        } else if (warm_hht) {
            // Keep the existing solver IDs for the 15- and 5-sweep runs.
            if ((s != 2 && s != 3) || (m != 3 && m != 4))
                continue;
        } else if ((s == 2 && m != 1 && m != 2) || (s == 3 && m != 1)) {
            continue;
        }
        ChParserMbsYAML parser;
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        std::string toggle = m == 4 ? "true" : "false";
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: " + methods[m] +
            "\n  time_step: " + (r ? "5e-4" : "1e-3") + "\n  max_iterations: " + (m == 5 ? "1" : "16") +
            "\n  rel_tolerance: 1e-6\n  abs_tolerance_states: 1e-9\n  abs_tolerance_multipliers: 1e-7\n"
            "  use_stepsize_control: " + toggle + "\n  use_modified_newton: " + toggle +
            "\nsolver:\n  type: " + solver.name + "\n  max_iterations: " +
            std::to_string(solver.iterations) + (solver.warm ? "\n  warm_start: true\n" : "\n") +
            ((minres && s != 13 && s != 28) || (gmres && s != 17 && s != 32) ||
                     (linearized_bicgstab && s != 24) ? "  tolerance: 1e-13\n" : "") +
            (solver.diagonal ? "" : "  enable_diagonal_preconditioner: false\n")));
        // Body controller cases include a lock so a change of frame or timing
        // also changes the constraints and reactions.
        const bool body_controller = cases[c].rfind("controller_", 0) == 0;
        const bool controller = cases[c].find("controller") != std::string::npos;
        auto model = head + (body_controller ? texts.at("joint_lock") : "") + texts.at(cases[c]);
        parser.LoadModelData(YAML::Load(model));
        auto sys = parser.CreateSystem();
        if (minres && sys->GetSolver()->GetType() != ChSolver::Type::MINRES)
            throw std::runtime_error("MINRES solver substitution");
        if (gmres && sys->GetSolver()->GetType() != ChSolver::Type::GMRES)
            throw std::runtime_error("GMRES solver substitution");
        if (linearized_bicgstab && sys->GetSolver()->GetType() != ChSolver::Type::BICGSTAB)
            throw std::runtime_error("BICGSTAB solver substitution");
        parser.Populate(*sys);
        auto drive = std::make_shared<Drive>();
        if (body_controller)
            parser.AttachLoadController(drive, "c", 0);
        else if (controller)
            parser.AttachMotorController(drive, "m", 0);
        auto it = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys->GetTimestepper());
        // The single-iteration control measures the returned velocity before
        // a large constraint residual changes the next step's right-hand side.
        int steps = linearized_bicgstab && solver.iterations == 1 ? 1 : (r ? 8 : 4);
        for (int step = 1; step <= steps; ++step) {
            out << s << ',' << m << ',' << c << ',' << r << ',';
            const double start = sys->GetChTime();
            bool threw = false;
            try {
                parser.DoStepDynamics();
            } catch (const std::runtime_error&) {
                threw = true;
            }
            if (controller && (drive->calls != step || drive->start != start ||
                           drive->elapsed != start + (r ? 5e-4 : 1e-3)))
                throw std::runtime_error("unexpected controller timing");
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
            auto link = sys->GetLinks().at(0);
            if (c == 13 || c == 14) {
                wrenches << s << ',' << m << ',' << c << ',' << r << ',' << step;
                std::stringstream text;
                text << std::setprecision(17);
                ChOutputASCII db(text, ChOutput::Mode::FRAMES);
                sys->WriteOutput(step, db);
                std::string key;
                while (text >> key && key != "Joint") {}
                int id;
                if (!(text >> id >> key) || id != link->GetIdentifier())
                    throw std::runtime_error("missing joint in ChSystem::WriteOutput");
                auto first = link->GetReaction1();
                auto second = link->GetReaction2();
                for (auto label : {"FORCE", "TORQUE"}) {
                    std::string field;
                    if (!(text >> key >> field >> key) || field != label || key != "1/2:")
                        throw std::runtime_error("missing reaction");
                    int side = 0;
                    for (const auto& load : {first, second}) {
                        if (side++ && (!(text >> key) || key != "|"))
                            throw std::runtime_error("missing second reaction");
                        const auto& vector = field == "FORCE" ? load.force : load.torque;
                        for (double x : {vector.x(), vector.y(), vector.z()}) {
                            double value;
                            if (!(text >> value) || value != x)
                                throw std::runtime_error("unexpected joint component");
                        }
                    }
                }
                for (const auto& load : {first, second}) {
                    for (const auto& vector : {load.force, load.torque})
                        wrenches << ',' << vector.x() << ',' << vector.y() << ',' << vector.z();
                }
                wrenches << '\n';
            }
            auto gaps = link->GetConstraintViolation();
            ChVectorDynamic<> reactions(sys->GetNumConstraints());
            sys->StateGatherReactions(reactions);
            if (gaps.size() != reactions.size() || gaps.size() != rows.at(c))
                throw std::runtime_error("unexpected constraint layout");
            out << ',' << reactions.size();
            for (int j = 0; j < 6; ++j)
                out << ',' << (j < gaps.size() ? gaps(j) : 0.);
            for (int j = 0; j < 6; ++j)
                out << ',' << (j < reactions.size() ? reactions(j) : 0.);
            out << '\n';
        }
    }
}
CPP
mbs_yaml_build
# Historical shared cores have different accepted step counts. The archive
# wrapper selects and verifies its rows without running the current HHT suite.
./reference "$out/mbs-yaml-integrators.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-joint-wrenches.csv"
if [[ ${3:-} == --archive ]]; then
    exit 0
fi
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 11006) exit 1 }' "$out/mbs-yaml-integrators.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 432) exit 1 }' "$out/mbs-yaml-joint-wrenches.csv"
./reference "$out/mbs-yaml-hht-warm.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-hht-warm-wrenches.csv" --warm-hht
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2286) exit 1 }' "$out/mbs-yaml-hht-warm.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-hht-warm-wrenches.csv"
./reference "$out/mbs-yaml-implicit-apgd.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-implicit-apgd-wrenches.csv" --apgd
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2355) exit 1 }' "$out/mbs-yaml-implicit-apgd.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-implicit-apgd-wrenches.csv"
./reference "$out/mbs-yaml-projected-apgd.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-projected-apgd-wrenches.csv" --projected-apgd
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-projected-apgd.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-projected-apgd-wrenches.csv"
./reference "$out/mbs-yaml-hht-apgd.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-hht-apgd-wrenches.csv" --hht-apgd
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 4616) exit 1 }' "$out/mbs-yaml-hht-apgd.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 192) exit 1 }' "$out/mbs-yaml-hht-apgd-wrenches.csv"
./reference "$out/mbs-yaml-projected-bb.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-projected-bb-wrenches.csv" --projected-bb
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-projected-bb.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-projected-bb-wrenches.csv"
./reference "$out/mbs-yaml-implicit-bb.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-implicit-bb-wrenches.csv" --implicit-bb
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2355) exit 1 }' "$out/mbs-yaml-implicit-bb.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-implicit-bb-wrenches.csv"
./reference "$out/mbs-yaml-hht-bb.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-hht-bb-wrenches.csv" --hht-bb
awk -F, '
    NF != 48 || /nan|inf/ {
        print FILENAME ": malformed HHT BB row " NR > "/dev/stderr"
        exit 1
    }
    $5 < 0 { stops = stops sprintf(" solver=%d method=%d case=%d refinement=%d status=%d\n", $1, $2, $3, $4, $5) }
    END {
        if (NR != 4648) {
            printf "%s: expected 4648 rows, got %d\n%s", FILENAME, NR, stops > "/dev/stderr"
            exit 1
        }
    }
' "$out/mbs-yaml-hht-bb.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 192) exit 1 }' "$out/mbs-yaml-hht-bb-wrenches.csv"
./reference "$out/mbs-yaml-projected-minres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-projected-minres-wrenches.csv" --projected-minres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-projected-minres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-projected-minres-wrenches.csv"
./reference "$out/mbs-yaml-projected-minres-warm.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-projected-minres-warm-wrenches.csv" --projected-minres-warm
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-projected-minres-warm.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-projected-minres-warm-wrenches.csv"
./reference "$out/mbs-yaml-projected-gmres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-projected-gmres-wrenches.csv" --projected-gmres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 4284) exit 1 }' "$out/mbs-yaml-projected-gmres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 168) exit 1 }' "$out/mbs-yaml-projected-gmres-wrenches.csv"
./reference "$out/mbs-yaml-linearized-bicgstab.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-linearized-bicgstab-wrenches.csv" --linearized-bicgstab
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 1938) exit 1 }' "$out/mbs-yaml-linearized-bicgstab.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 76) exit 1 }' "$out/mbs-yaml-linearized-bicgstab-wrenches.csv"
./reference "$out/mbs-yaml-linearized-minres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-linearized-minres-wrenches.csv" --linearized-minres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-linearized-minres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-linearized-minres-wrenches.csv"
./reference "$out/mbs-yaml-linearized-gmres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-linearized-gmres-wrenches.csv" --linearized-gmres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 4284) exit 1 }' "$out/mbs-yaml-linearized-gmres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 168) exit 1 }' "$out/mbs-yaml-linearized-gmres-wrenches.csv"
./reference "$out/mbs-yaml-implicit-minres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-implicit-minres-wrenches.csv" --implicit-minres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2234) exit 1 }' "$out/mbs-yaml-implicit-minres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-implicit-minres-wrenches.csv"
./reference "$out/mbs-yaml-implicit-gmres.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-implicit-gmres-wrenches.csv" --implicit-gmres
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 3685) exit 1 }' "$out/mbs-yaml-implicit-gmres.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 168) exit 1 }' "$out/mbs-yaml-implicit-gmres-wrenches.csv"
./reference "$out/mbs-yaml-linearized-minres-warm.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-linearized-minres-warm-wrenches.csv" --linearized-minres-warm
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 2448) exit 1 }' "$out/mbs-yaml-linearized-minres-warm.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 96) exit 1 }' "$out/mbs-yaml-linearized-minres-warm-wrenches.csv"
./reference "$out/mbs-yaml-linearized-gmres-warm.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-linearized-gmres-warm-wrenches.csv" --linearized-gmres-warm
awk -F, 'NF != 48 || /nan|inf/ { exit 1 } END { if (NR != 4284) exit 1 }' "$out/mbs-yaml-linearized-gmres-warm.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 168) exit 1 }' "$out/mbs-yaml-linearized-gmres-warm-wrenches.csv"
