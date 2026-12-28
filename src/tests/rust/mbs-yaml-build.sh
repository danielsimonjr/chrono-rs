#!/usr/bin/env bash
# Usage: bash mbs-yaml-build.sh BUILD OUT (shared Chrono_core)
# Loads each wrapper rust/tests/mbs-build-*.yaml with the real ChParserMbsYAML,
# builds the system with CreateSystem and Populate, attaches the external
# controllers of the inverted pendulum models (load (10 sin 20t, 0, 0) N on the
# cart, motor force 5 cos 10t N; load (1 + sin 20t, 2, -1) N on the ball of the
# framed model, which is placed with a model frame and the prefix "framed_"), and steps with ChParserMbsYAML::DoStepDynamics.
# The point_joints model holds a point-line and a point-plane joint; the spindles model holds SPEED rotation
# motors with the REVOLUTE, CYLINDRICAL and FREE spindles.
# Every 20th of 400 steps (1e-4 s each) it writes, for every body in the order of
# the model file, the rows
#   model,step,body,time,x,y,z,e0,e1,e2,e3,vx,vy,vz,wx,wy,wz
# to OUT/mbs-yaml-build.csv: center of mass position, rotation of the centroidal
# frame, velocity of the center and angular velocity in world axes. Numbers have
# 17 significant digits. When the solver throws during a step (ChSolverBB refuses
# a system with stiffness or damping blocks), the rows of that model end with a
# row whose step and body are -1 and whose other values are 0.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mbs-yaml-build.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
flags=(-std=c++17 -g0 -O0 -ffp-contract=off -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
cd "$tmp"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>

using namespace chrono;
using namespace chrono::parsers;

class Load : public ChLoadController {
  public:
    void Synchronize(double time) override { t = time; }
    ChVector3d GetLoad() const override { return ChVector3d(10 * std::sin(20 * t), 0, 0); }
    double t = 0;
};

// The controller of the framed model: nonzero at the first step.
class Push : public ChLoadController {
  public:
    void Synchronize(double time) override { t = time; }
    ChVector3d GetLoad() const override { return ChVector3d(1 + std::sin(20 * t), 2, -1); }
    double t = 0;
};

class Motor : public ChMotorController {
  public:
    void Synchronize(double time) override { t = time; }
    double GetActuation() const override { return 5 * std::cos(10 * t); }
    double t = 0;
};

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    for (int model = 2; model < argc; model++) {
        ChParserMbsYAML parser(std::string(argv[model]), false);
        auto sys = parser.CreateSystem();
        // The framed model is placed with a model frame and a name prefix.
        if (parser.GetName() == "Framed")
            parser.Populate(*sys, ChFramed(ChVector3d(0.3, -0.2, 0.1), ChQuaterniond(0.5, 0.5, 0.5, 0.5)), "framed_");
        else
            parser.Populate(*sys);
        // Body names in the order of the model file.
        auto wrapper = std::filesystem::path(argv[model]);
        auto file = YAML::LoadFile((wrapper.parent_path() / YAML::LoadFile(argv[model])["model"].as<std::string>()).string());
        std::vector<std::shared_ptr<ChBodyAuxRef>> bodies;
        for (const auto& b : file["model"]["bodies"])
            bodies.push_back(parser.FindBodyByName(b["name"].as<std::string>()));
        if (parser.GetName() == "Inverted_pendulum_LOAD")
            parser.AttachLoadController(chrono_types::make_shared<Load>(), "cart_controller", 0);
        if (parser.GetName() == "Framed")
            parser.AttachLoadController(chrono_types::make_shared<Push>(), "push", 0);
        if (parser.GetName() == "Inverted_pendulum_MOTOR")
            parser.AttachMotorController(chrono_types::make_shared<Motor>(), "cart_controller", 0);
        for (int step = 0; step <= 400; step++) {
            try {
                if (step)
                    parser.DoStepDynamics();
            } catch (const std::exception&) {
                // The solver refuses the system: one row marks the model.
                out << model - 2 << ",-1,-1";
                for (int i = 0; i < 14; i++)
                    out << ",0";
                out << '\n';
                break;
            }
            if (step % 20)
                continue;
            for (size_t index = 0; index < bodies.size(); index++) {
                const auto& body = bodies[index];
                const auto& p = body->GetPos();
                const auto& q = body->GetRot();
                const auto& v = body->GetPosDt();
                const auto& w = body->GetAngVelParent();
                out << model - 2 << ',' << step << ',' << index << ',' << sys->GetChTime() << ',' << p.x()
                    << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ','
                    << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y()
                    << ',' << w.z() << '\n';
            }
        }
    }
}
CPP

# Include the bundled YAML reader in the reference executable itself, so a
# shared core built without optional YAML or parser modules suffices.
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
"$compiler" "${flags[@]}" -c "$root/src/chrono/input_output/ChUtilsYAML.cpp"
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h")
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" \
    "$root/src/chrono/input_output/ChOutput.cpp" "$root/src/chrono/assets/ChVisualSystem.cpp"
# Keep the core ChSystem layout and omit the unrelated FEA loader.
printf '#include "chrono/physics/ChSystem.h"\n#undef CHRONO_FEA\n' > rigid_only.h
"$compiler" "${flags[@]}" -include "$PWD/rigid_only.h" -c \
    "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" reference.cpp
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference
tests="$root/rust/tests"
./reference "$out/mbs-yaml-build.csv" \
    "$tests/mbs-build-slider_crank_reduced.yaml" "$tests/mbs-build-cylindrical_joint.yaml" \
    "$tests/mbs-build-bushing.yaml" "$tests/mbs-build-inverted_pendulum_load.yaml" \
    "$tests/mbs-build-inverted_pendulum_motor.yaml" "$tests/mbs-build-synthetic.yaml" \
    "$tests/mbs-build-framed.yaml" "$tests/mbs-build-point_joints.yaml" \
    "$tests/mbs-build-spindles.yaml"
awk -F, 'NF != 17 { exit 1 }' "$out/mbs-yaml-build.csv"
