#!/usr/bin/env bash
# Usage: bash mbs-yaml-kinds.sh BUILD OUT (shared Chrono_core)
# Every joint, bushing, constraint, TSDA, RSDA, body load, load controller and motor kind of the ChParserMbsYAML
# schema: each case of rust/tests/mbs-yaml-kinds-models.yaml (its header and one '# case' section) is loaded with
# LoadModelData, next to the settings below (gravity (0.5, -1, -9.81) m/s^2, ChSolverSparseLU, linearized implicit
# Euler, steps of 1 ms). CreateSystem, Populate and 20 DoStepDynamics follow. The controllers integrate their own
# state in Advance: x += dt cos(5 t) with the time t of Synchronize; the motor takes 0.4 + x + 2 t, the load
# (1 + x, -2 + t, 3 x). A POSITION motor takes a tenth of it.
# Rows of OUT/mbs-yaml-kinds.csv: case, step, body (0 arm, 1 tip), time, center of mass position (3), rotation of the
# centroidal frame (4), velocity of the center (3), angular velocity in world axes (3). 17 significant digits.
# mbs-yaml-map-forces.csv gives the pre-step length, speed, force and stop contribution for each 1 ms step.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/utils/ChForceFunctors.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;
using namespace chrono::parsers;

struct State {
    double t = 0, x = 0;
    void Advance(double dt) { x += dt * std::cos(5 * t); }
};
class Load : public ChLoadController {
  public:
    void Synchronize(double time) override { s.t = time; }
    void Advance(double dt) override { s.Advance(dt); }
    ChVector3d GetLoad() const override { return ChVector3d(1 + s.x, -2 + s.t, 3 * s.x); }
    State s;
};
class Motor : public ChMotorController {
  public:
    Motor(double scale) : scale(scale) {}
    void Synchronize(double time) override { s.t = time; }
    void Advance(double dt) override { s.Advance(dt); }
    double GetActuation() const override { return scale * (0.4 + s.x + 2 * s.t); }
    State s;
    double scale;
};

int main(int, char** argv) {
    std::ofstream forces(argv[3]);
    forces << std::setprecision(17);
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    std::ifstream file(argv[2]);
    std::string head, line;
    std::vector<std::string> names, texts;
    while (std::getline(file, line)) {
        if (line.rfind("# case ", 0) == 0) {
            names.push_back(line.substr(7));
            texts.emplace_back();
        } else {
            (names.empty() ? head : texts.back()) += line + "\n";
        }
    }
    for (size_t i = 0; i < texts.size(); i++) {
        ChParserMbsYAML parser;
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  time_step: 1e-3\n"
            "solver:\n  type: SPARSE_LU\n"));
        auto model = YAML::Load(head + texts[i]);
        parser.LoadModelData(model);
        auto sys = parser.CreateSystem();
        parser.Populate(*sys);
        if (model["model"]["load_controllers"])
            parser.AttachLoadController(chrono_types::make_shared<Load>(), "c", 0);
        if (names[i].rfind("motor_", 0) == 0 && names[i].find("_controller") != std::string::npos)
            parser.AttachMotorController(
                chrono_types::make_shared<Motor>(names[i].find("position") != std::string::npos ? 0.1 : 1.0), "m", 0);
        for (int step = 0; step <= 20; step++) {
            if (step && names[i] == "tsda_map_stops") {
                auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(sys->SearchLink("s"));
                if (!spring)
                    return 1;
                auto law = std::dynamic_pointer_cast<utils::MapSpringDamperForce>(spring->GetForceFunctor());
                if (!law)
                    return 2;
                auto tip = parser.FindBodyByName("tip");
                auto delta = tip->GetPos() - ChVector3d(0.1, 0.15, 0.35);
                double length = delta.Length();
                double speed = Vdot(tip->GetPosDt(), delta) / length;
                double force = law->evaluate(sys->GetChTime(), spring->GetRestLength(), length, speed, *spring);
                forces << step << ',' << length << ',' << speed << ',' << force << ',' << law->evaluate_stops(length) << '\n';
            }
            if (step)
                parser.DoStepDynamics();
            for (int b = 0; b < 2; b++) {
                auto body = parser.FindBodyByName(b ? "tip" : "arm");
                const auto& p = body->GetPos();
                const auto& q = body->GetRot();
                const auto& v = body->GetPosDt();
                auto w = body->GetAngVelParent();
                out << i << ',' << step << ',' << b << ',' << sys->GetChTime() << ',' << p.x() << ',' << p.y() << ','
                    << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ','
                    << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
            }
        }
        std::cout << i << ' ' << names[i] << '\n';
    }
}
CPP
mbs_yaml_build
./reference "$out/mbs-yaml-kinds.csv" "$root/rust/tests/mbs-yaml-kinds-models.yaml" "$out/mbs-yaml-map-forces.csv"
awk -F, 'NF != 17 || /nan|inf/ { exit 1 }' "$out/mbs-yaml-kinds.csv"
awk -F, 'NF != 5 || /nan|inf/ { exit 1 } $5 > 0 { bump = 1 } $5 < 0 { rebound = 1 }
    END { if (NR != 20 || !bump || !rebound) exit 1 }' "$out/mbs-yaml-map-forces.csv"
