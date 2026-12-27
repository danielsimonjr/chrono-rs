#!/usr/bin/env bash
# Usage: bash mbs-yaml-instances.sh BUILD OUT (shared Chrono_core)
# Several instances of a model in one system by the real ChParserMbsYAML: Populate, Depopulate, the Find functions, the
# external controllers, the output components and the cable meshes. The models are rust/tests/mbs-yaml-instances-model.yaml
# and -cables.yaml; gravity (0.5, -1, -9.81) m/s^2, ChSolverSparseLU, linearized implicit Euler, steps of 1 ms. The
# frames of instances 0, 1 and 2 have the origins (1, 0, 0.5), (-1, 0.5, 0), (0, 0, 2) and the angles 0.4 about Z, -0.7 about
# X and 0.2 about Y; the prefixes are "a_", "b_" and "c_". Each case runs in a process of its own, since some crash.
# Cases: 0 push attached to instance 0 and spin to 1; 1 push attached to 0, then to
# 1; 2 spin attached to 0 while 1 is current; 3 Depopulate(0) after 5 steps of the model without
# loads, motors and the bushing; 4 the
# Apply functions before each step; 5 as 3 with Depopulate(1); 6 the output of case 0 after each 10 steps; 7 the cable
# model at the identity; 8 two cable models, the second at frame 1; 9 the errors; 10 to 12 calls that crash:
# FindBodyByName after Depopulate(0), Populate after Depopulate, WriteOutput with format NONE, 13 a step after Depopulate of
# the model with loads and motors; 14 Depopulate(0) of the model with the bushing, but without loads and motors.
# The controllers read the body b4 (or the time) of their instance in Synchronize and integrate it in Advance.
# Rows of OUT/mbs-yaml-instances.csv, padded with zeros to 44 numbers: case, kind, then
#   kind 0: step, slot of FindBodiesByName, body (its position in the file), time, center (3), rotation (4), velocity (3),
#     angular velocity in world axes (3)
#   kind 1: call number, 0 or the code of the exception (1 + its position in the list `messages`) or minus the signal
#   kind 2: output frame, component list, 26 * instance + name, count of numbers, the numbers that ChOutputASCII writes
#   kind 3: step, slot of FindMeshesByName, node, position (3), slope (3), velocity (3)
#   kind 4: call number, value
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/assets/ChVisualShapeFEA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include <cmath>
#include <csignal>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <regex>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

using namespace chrono;
using namespace chrono::parsers;

const std::vector<std::string> messages = {"No YAML model loaded", "No MBS model loaded", "Incorrect model instance number",
                                           "Invalid body name", "Invalid motor name", "Invalid controller name", "Invalid motor"};
const std::vector<std::string> bodies = {"ground", "b1", "b2", "b3", "b4", "b5", "b6", "b7"};
const ChFramed frames[3] = {ChFramed(ChVector3d(1, 0, 0.5), QuatFromAngleZ(0.4)), ChFramed(ChVector3d(-1, 0.5, 0), QuatFromAngleX(-0.7)),
                            ChFramed(ChVector3d(0, 0, 2), QuatFromAngleY(0.2))};
const char* prefixes[3] = {"a_", "b_", "c_"};

std::string text_of(const std::string& path, bool drives = true) {
    std::ifstream file(path);
    std::string text, line;
    while (std::getline(file, line)) {
        if (!drives && line == "# with drives")
            break;
        text += line + "\n";
    }
    return text;
}

class Load : public ChLoadController {
  public:
    void Initialize(const ChParserMbsYAML& parser, int instance) override { body = parser.FindBodyByName("b4", instance); }
    void Synchronize(double time) override { speed = body->GetPosDt().z() + time; }
    void Advance(double dt) override { x += dt * (1 + speed); }
    ChVector3d GetLoad() const override { return ChVector3d(1 + x, -2 + speed, 3 * x); }
    std::shared_ptr<ChBody> body;
    double speed = 0, x = 0;
};
class Motor : public ChMotorController {
  public:
    void Initialize(const ChParserMbsYAML&, int instance) override { gain = 1 + instance; }
    void Synchronize(double time) override { t = time; }
    void Advance(double dt) override { x += dt * std::cos(5 * t); }
    double GetActuation() const override { return gain * (0.4 + x + 2 * t); }
    double gain = 0, t = 0, x = 0;
};

struct Parser : ChParserMbsYAML {
    void OutputTo(std::ostream& stream) {
        m_output_settings.format = ChOutput::Format::ASCII;
        m_output_db = std::make_shared<ChOutputASCII>(stream, ChOutput::Mode::FRAMES);
    }
};

std::ofstream out;
int number;
void row(int kind, std::vector<double> values) {
    values.insert(values.begin(), {double(number), double(kind)});
    values.resize(std::max<size_t>(values.size(), 44), 0.);
    for (size_t i = 0; i < values.size(); i++)
        out << (i ? "," : "") << values[i];
    out << std::endl;
}
int code(const std::function<void()>& call) {
    try {
        call();
    } catch (const std::runtime_error& e) {
        auto at = std::find(messages.begin(), messages.end(), e.what());
        return 1 + int(at - messages.begin());
    }
    return 0;
}

struct Scene {
    Parser parser;
    std::shared_ptr<ChSystem> sys;
    Scene(const std::string& model) {
        parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n"));
        parser.LoadSolverData(YAML::Load(
            "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  time_step: 1e-3\n"
            "solver:\n  type: SPARSE_LU\n"));
        parser.LoadModelData(YAML::Load(model));
        sys = parser.CreateSystem();
    }
    void Populate(int n) {
        for (int i = 0; i < n; i++)
            parser.Populate(*sys, frames[i], prefixes[i]);
    }
    void States(int step) {
        for (size_t b = 1; b < bodies.size(); b++) {
            auto list = parser.FindBodiesByName(bodies[b]);
            for (size_t i = 0; i < list.size(); i++) {
                auto p = list[i]->GetPos();
                auto q = list[i]->GetRot();
                auto v = list[i]->GetPosDt();
                auto w = list[i]->GetAngVelParent();
                row(0, {double(step), double(i), double(b), sys->GetChTime(), p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(),
                        v.x(), v.y(), v.z(), w.x(), w.y(), w.z()});
            }
        }
    }
    void Cables(int step) {
        auto meshes = parser.FindMeshesByName("cable");
        for (size_t i = 0; i < meshes.size(); i++)
            for (unsigned int k = 0; k < meshes[i]->GetNumNodes(); k++) {
                auto n = std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(meshes[i]->GetNode(k));
                auto p = n->GetPos(), d = n->GetSlope1(), v = n->GetPosDt();
                row(3, {double(step), double(i), double(k), p.x(), p.y(), p.z(), d.x(), d.y(), d.z(), v.x(), v.y(), v.z()});
            }
        auto weights = parser.FindBodiesByName("weight");
        for (size_t i = 0; i < weights.size(); i++) {
            auto p = weights[i]->GetPos();
            auto q = weights[i]->GetRot();
            auto v = weights[i]->GetPosDt();
            auto w = weights[i]->GetAngVelParent();
            row(0, {double(step), double(i), 1, sys->GetChTime(), p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(),
                    v.z(), w.x(), w.y(), w.z()});
        }
    }
    void Run(int from, int to) {
        for (int step = from; step <= to; step++) {
            parser.DoStepDynamics();
            States(step);
        }
    }
};

// The numbers of each block of a ChOutputASCII frame, by list and name.
void Output(int frame, const std::string& text) {
    const std::vector<std::string> kinds = {"Body ", "Joint ", "Body-body load ", "TSDA ", "RSDA ", "Lin motor ", "Rot motor ", "FEA node "};
    const std::vector<std::string> names = {"ground", "b1",    "b2",    "b3",    "b4",   "b5",    "b6",   "b7",
                                            "pin",    "mount", "rod",   "spring", "twist", "slide", "spin", "cable"};
    std::istringstream in(text);
    std::string line;
    std::vector<double> values;
    double list = -1, name = 0;
    auto flush = [&] {
        if (list >= 0) {
            std::vector<double> r = {double(frame), list, name, double(values.size())};
            r.insert(r.end(), values.begin(), values.end());
            row(2, r);
        }
        list = -1;
        values.clear();
    };
    const std::regex token("[-+]?[0-9][0-9.]*(e[-+]?[0-9]+)?");
    while (std::getline(in, line)) {
        if (line.rfind("  ", 0) != 0) {
            flush();
            for (size_t k = 0; k < kinds.size(); k++)
                if (line.rfind(kinds[k], 0) == 0) {
                    auto quote = line.find('\'');
                    auto full = line.substr(quote + 1, line.size() - quote - 2);
                    auto at = std::find(names.begin(), names.end(), full.substr(2));
                    list = double(k);
                    name = 26. * (full[0] - 'a') + double(at - names.begin());
                    if (k == 7)
                        values.push_back(std::stod(line.substr(9)));
                }
            continue;
        }
        auto body = line.substr(line.find(':') + 1);
        for (std::sregex_iterator i(body.begin(), body.end(), token), end; i != end; ++i)
            values.push_back(std::stod(i->str()));
    }
    flush();
}

int main(int, char** argv) {
    const std::string dir = argv[2];
    const std::string machine = text_of(dir + "/mbs-yaml-instances-model.yaml");
    const std::string bare = text_of(dir + "/mbs-yaml-instances-model.yaml", false);
    // Without the bushing, which Depopulate leaves in the load container.
    const auto mount = bare.find("    - name: mount"), after = bare.find("  constraints:");
    const std::string plain = bare.substr(0, mount) + bare.substr(after);
    const std::string cables = text_of(dir + "/mbs-yaml-instances-cables.yaml");
    const auto push = [] { return std::make_shared<Load>(); };
    const auto spin = [] { return std::make_shared<Motor>(); };
    const std::vector<std::function<void()>> cases = {
        [&] {
            Scene s(machine);
            s.Populate(2);
            s.parser.AttachLoadController(push(), "push", 0);
            s.parser.AttachMotorController(spin(), "spin", 1);
            s.States(0);
            s.Run(1, 20);
        },
        [&] {
            Scene s(machine);
            s.Populate(2);
            s.parser.AttachLoadController(push(), "push", 0);
            s.parser.AttachLoadController(push(), "push", 1);
            s.Run(1, 20);
        },
        [&] {
            Scene s(machine);
            s.Populate(2);
            s.parser.AttachMotorController(spin(), "spin", 0);
            s.Run(1, 20);
        },
        [&] {
            Scene s(plain);
            s.Populate(3);
            s.Run(1, 5);
            s.parser.Depopulate(*s.sys, 0);
            row(4, {0, double(s.parser.GetNumInstances())});
            row(4, {1, double(s.parser.FindBodiesByName("b1").size())});
            s.Run(6, 20);
        },
        [&] {
            Scene s(machine);
            s.Populate(2);
            for (int step = 1; step <= 20; step++) {
                double t = s.sys->GetChTime();
                s.parser.ApplyLoadControllerLoads({{"push", ChVector3d(1 + t, 2, -3)}});
                s.parser.ApplyMotorControllerActuations({{"spin", 0.3 + 4 * t}});
                s.Run(step, step);
            }
        },
        [&] {
            Scene s(plain);
            s.Populate(3);
            s.Run(1, 5);
            s.parser.Depopulate(*s.sys, 1);
            s.Run(6, 20);
        },
        [&] {
            Scene s(machine);
            s.Populate(2);
            s.parser.AttachLoadController(push(), "push", 0);
            s.parser.AttachMotorController(spin(), "spin", 1);
            for (int frame = 0; frame < 3; frame++) {
                if (frame)
                    for (int i = 0; i < 10; i++)
                        s.parser.DoStepDynamics();
                std::ostringstream text;
                text << std::setprecision(17);
                s.parser.OutputTo(text);
                s.parser.WriteOutput(frame, s.sys->GetChTime());
                Output(frame, text.str());
            }
        },
        [&] {
            Scene s(cables);
            s.parser.Populate(*s.sys, ChFramed(), "a_");
            s.Cables(0);
            for (int step = 1; step <= 20; step++) {
                s.parser.DoStepDynamics();
                s.Cables(step);
            }
            std::ostringstream text;
            text << std::setprecision(17);
            s.parser.OutputTo(text);
            s.parser.WriteOutput(0, s.sys->GetChTime());
            Output(0, text.str());
            auto mesh = s.parser.FindMeshByName("cable");
            auto model = mesh->GetVisualModel();
            row(4, {0, double(model->GetNumShapesFEA())});
            for (unsigned int i = 0; i < model->GetNumShapesFEA(); i++) {
                auto shape = model->GetShapeFEA(i);
                row(4, {double(i + 1), double(shape->GetFEMdataType()), double(shape->GetFEMglyphType()),
                        double(shape->GetColormapType()), shape->GetSymbolsThickness()});
            }
        },
        [&] {
            Scene s(cables);
            s.parser.Populate(*s.sys, ChFramed(), "a_");
            s.parser.Populate(*s.sys, frames[1], "b_");
            s.Cables(0);
            for (int step = 1; step <= 20; step++) {
                s.parser.DoStepDynamics();
                s.Cables(step);
            }
            // Node 7 of the list that both instances share is node 2 of the second.
            auto n = s.parser.FindNodeXYZ("cable", 7, 0);
            row(4, {0, n->GetPos().x(), n->GetPos().y(), n->GetPos().z()});
            for (int i = 0; i < 2; i++)
                row(4, {double(1 + i), double(s.parser.FindMeshByName("cable", i)->GetVisualModel()->GetNumShapesFEA())});
        },
        [&] {
            Parser empty;
            ChSystemNSC sys;
            row(1, {0, double(empty.HasModelData()), double(empty.HasSolverData()), double(empty.GetNumInstances())});
            row(1, {1, double(code([&] { empty.Populate(sys); }))});
            row(1, {2, double(empty.GetNumInstances())});
            row(1, {3, double(code([&] { empty.AttachLoadController(push(), "push", 0); }))});
            row(1, {4, double(code([&] { empty.AttachMotorController(spin(), "spin", 0); }))});
            auto plain = empty.CreateSystem();
            auto g = plain->GetGravitationalAcceleration();
            row(1, {5, double(plain->GetContactMethod() == ChContactMethod::NSC), g.x(), g.y(), g.z()});
            Scene s(machine);
            auto& p = s.parser;
            row(1, {6, double(p.HasModelData()), double(p.HasSolverData()), double(p.GetNumInstances())});
            row(1, {7, double(code([&] { p.AttachLoadController(push(), "push", 0); }))});
            s.Populate(1);
            row(1, {8, double(code([&] { p.AttachLoadController(push(), "none", 0); }))});
            row(1, {9, double(code([&] { p.AttachLoadController(push(), "push", 1); }))});
            row(1, {10, double(code([&] { p.AttachMotorController(spin(), "none", 0); }))});
            row(1, {11, double(code([&] { p.AttachMotorController(spin(), "slide", 0); }))});
            row(1, {12, double(code([&] { p.AttachMotorController(spin(), "spin", 1); }))});
            row(1, {13, double(code([&] { p.FindBodyByName("none"); }))});
            row(1, {14, double(code([&] { p.FindBodyByName("b1", 1); }))});
            row(1, {15, double(code([&] { p.FindMotorByName("none"); }))});
            row(1, {16, double(code([&] { p.FindMotorByName("spin", 1); }))});
            row(1, {17, double(code([&] { p.FindMeshByName("none"); }))});
            row(1, {18, double(code([&] { p.FindNodeXYZ("none", 0); }))});
            row(1, {19, double(code([&] { p.FindNodeXYZrot("none", 0); }))});
            row(1, {20, double(code([&] { p.ApplyLoadControllerLoads({{"none", VNULL}}); }))});
            row(1, {21, double(code([&] { p.ApplyMotorControllerActuations({{"none", 0}}); }))});
            row(1, {22, double(code([&] { p.ApplyMotorControllerActuations({{"slide", 0}}); }))});
            row(1, {23, double(p.FindBodiesByName("none").size() + p.FindMotorsByName("none").size() + p.FindMeshesByName("none").size())});
        },
        [&] {
            Scene s(bare);
            s.Populate(2);
            s.parser.Depopulate(*s.sys, 0);
            auto body = s.parser.FindBodyByName("b1");
            row(4, {0, body->GetPos().x()});
        },
        [&] {
            Scene s(bare);
            s.Populate(2);
            s.parser.Depopulate(*s.sys, 0);
            row(4, {0, double(s.parser.Populate(*s.sys, frames[2], "c_"))});
        },
        [&] {
            Scene s(machine);
            s.Populate(1);
            s.parser.WriteOutput(0, 0.);
            row(4, {0, 0});
        },
        [&] {
            Scene s(machine);
            s.Populate(2);
            s.parser.Depopulate(*s.sys, 0);
            s.Run(1, 1);
        },
        [&] {
            Scene s(bare);
            s.Populate(2);
            s.parser.Depopulate(*s.sys, 0);
            s.Run(1, 20);
        },
    };
    for (number = 0; number < int(cases.size()); number++) {
        std::cout.flush();
        if (fork() == 0) {
            alarm(60);
            out.open(argv[1], std::ios::app);
            out << std::setprecision(17);
            cases[number]();
            out.close();
            _exit(0);
        }
        int status = 0;
        wait(&status);
        std::cerr << "case " << number << " status " << status << "\n";
        if (WIFSIGNALED(status)) {
            out.open(argv[1], std::ios::app);
            row(1, {0, -double(WTERMSIG(status))});
            out.close();
        }
    }
}
CPP
mbs_yaml_build
rm -f "$out/mbs-yaml-instances.csv"
./reference "$out/mbs-yaml-instances.csv" "$root/rust/tests"
