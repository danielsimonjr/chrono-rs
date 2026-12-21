#!/usr/bin/env bash
# Usage: bash parser-yaml.sh BUILD OUT
# CSV: step, body, time, dt, end time, bodies, links, iterations, omega,
# sharpness, gravity XYZ, fixed, mass, principal moments XYZ, position XYZ,
# orientation WXYZ, world linear and angular velocities, initial joint location
# and axis, command probe time and value, TSDA free/current lengths, motor speed
# and torque. Body and joint columns use the independent orders in main().
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
flags=(-std=c++17 -g0 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
cd "$tmp"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include <array>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace chrono;

void xyz(std::ostream& out, const ChVector3d& p) {
    out << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    parsers::ChParserMbsYAML parser(std::string(argv[1]), false);
    auto sys = parser.CreateSystem();
    parser.Populate(*sys);
    auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(parser.FindMotorByName("ground_crank"));
    auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(sys->SearchLink("spring"));
    auto solver = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys->GetSolver());
    if (!motor || !spring || !solver || sys->GetContactMethod() != ChContactMethod::SMC ||
        sys->GetSolverType() != ChSolver::Type::BARZILAIBORWEIN ||
        sys->GetTimestepperType() != ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED ||
        parser.GetName() != "Slider-crank")
        throw std::runtime_error("unexpected YAML setup");
    // The YAML defaults come from ChContactMaterialData, not ChContactMaterialSMC.
    for (bool slider : {true, false}) {
        auto body = parser.FindBodyByName(slider ? "slider" : "ball");
        auto model = body->GetCollisionModel();
        if (!model || model->GetNumShapes() != 1) throw std::runtime_error("missing collision shape");
        auto mat = std::dynamic_pointer_cast<ChContactMaterialSMC>(model->GetShapeInstance(0).shape->GetMaterial());
        if (!mat || mat->GetYoungModulus() != 2e7f || mat->GetPoissonRatio() != 0.3f ||
            mat->GetStaticFriction() != (slider ? 0.4f : 0.6f) || mat->GetRestitution() != (slider ? 0.01f : 0.4f))
            throw std::runtime_error("unexpected YAML collision material");
    }
    const std::array<std::string, 5> names{"ground","crank","slider","rod","ball"};
    const std::array<std::string, 5> links{"ground_slider","crank_rod","rod_slider","ground_ball","ground_crank"};
    const std::array<double, 9> probes{0,0.125,1.5,4.5,6,8.25,10,12.75,16.5};
    std::array<ChFramed, 5> joints;
    for (size_t i=0;i<5;i++) {
        auto link = std::dynamic_pointer_cast<ChLink>(sys->SearchLink(links[i]));
        if (!link) throw std::runtime_error("missing joint");
        joints[i] = link->GetFrame1Abs();
    }
    auto speed = motor->GetMotorFunction();
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
    for (size_t step=0; step<probes.size(); ++step) {
        if (step && !sys->DoStepDynamics(parser.GetTimestep())) return 2;
        for (size_t i=0;i<5;i++) {
            auto body = parser.FindBodyByName(names[i]);
            out << step << ',' << i << ',' << sys->GetChTime() << ',' << parser.GetTimestep() << ',' << parser.GetEndtime()
                << ',' << sys->GetBodies().size() << ',' << sys->GetLinks().size()
                << ',' << solver->GetMaxIterations() << ',' << solver->GetOmega() << ',' << solver->GetSharpnessLambda();
            xyz(out, sys->GetGravitationalAcceleration());
            out << ',' << body->IsFixed() << ',' << body->GetMass();
            xyz(out, body->GetInertiaXX());
            xyz(out, body->GetPos());
            const auto& q = body->GetRot();
            out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(out, body->GetPosDt());
            xyz(out, body->GetAngVelParent());
            xyz(out, joints[i].GetPos());
            xyz(out, joints[i].GetRot().Rotate(i==2 ? VECT_X : VECT_Z));
            out << ',' << probes[step] << ',' << speed->GetVal(probes[step])
                << ',' << spring->GetRestLength() << ',' << spring->GetLength()
                << ',' << motor->GetMotorAngleDt() << ',' << motor->GetMotorTorque() << '\n';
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
./reference "$root/data/yaml/mbs/mbs.yaml" "$out/cpp.csv"
awk -F, 'NF != 43 { exit 1 } END { if (NR != 45) exit 1 }' "$out/cpp.csv"
