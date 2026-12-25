#!/usr/bin/env bash
# Usage: bash models-tire-visual.sh BUILD OUT
# The visualization of the tire classes of chrono_models/vehicle/generic/tire and chrono_models/vehicle/feda. Writes:
#  - tire-visual.tsv: the mesh files, the visualization width where it is not the tire width, and the title and file
#    name of GenerateCharacteristicPlots, as keys of the tire descriptions (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/tire-visual.tsv.
#  - models-tire-visual.csv, headerless, 17 significant digits: the records of tire-visual.sh for the classes
#    Generic_FialaTire (0), Generic_Pac02Tire (1), Generic_Pac89Tire (2), Generic_TMeasyTire (3),
#    Generic_TMsimpleTire (4), FEDA_Pac02Tire at 0 Pa (5), FEDA_TMeasyTire (6) and FEDA_TMsimpleTire (7), on
#    Generic_Wheel or FEDA_Wheel.
#  - models-tire-plots.csv: the files that GenerateCharacteristicPlots("plots") of the tires 3, 4, 6 and 7 with the part
#    name "Tire" writes: the tire index and the path, then the tire index and each line of the file.
#  - models-rim-shape.csv, headerless, 17 significant digits: the collision shapes of the spindle after
#    ChWheel::Initialize: wheel (0 Generic_Wheel, 1 FEDA_Wheel), side (0 left, 1 right), offset [m] and, for the cylinder
#    that Generic_Wheel::Construct adds, its radius and height [m], position xyz [m] and quaternion.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tire-visual.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include "chrono_models/vehicle/feda/FEDA_Pac02Tire.h"
#include "chrono_models/vehicle/feda/FEDA_TMeasyTire.h"
#include "chrono_models/vehicle/feda/FEDA_TMsimpleTire.h"
#include "chrono_models/vehicle/feda/FEDA_Wheel.h"
#include "chrono_models/vehicle/generic/Generic_Wheel.h"
#include "chrono_models/vehicle/generic/tire/Generic_FialaTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_Pac02Tire.h"
#include "chrono_models/vehicle/generic/tire/Generic_Pac89Tire.h"
#include "chrono_models/vehicle/generic/tire/Generic_TMeasyTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_TMsimpleTire.h"
#include "models-doc.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "tire-visual.h"

namespace fs = std::filesystem;
using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream table, plots;
static int count = 0;

// Description rows and records of one class. `title` is the text that the class passes to WritePlots.
template <class W, class T>
static void tire(const std::string& vehicle, const std::string& name, const std::string& title, T make) {
    const int i = count++;
    auto wheel = [] { return chrono_types::make_shared<W>("Wheel"); };
    auto t = make();
    using Tire = typename std::remove_reference<decltype(*t)>::type;
    ChSystemNSC sys;
    auto spindle = chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto w = wheel();
    w->Initialize(nullptr, spindle, LEFT, 0);
    w->SetTire(t);
    t->Initialize(w);
    modeldoc::Doc d;
    d.vehicle = vehicle, d.name = name;
    d.s("Visualization|Mesh Filename Left", Tire::m_meshFile_left);
    d.s("Visualization|Mesh Filename Right", Tire::m_meshFile_right);
    if (t->GetVisualizationWidth() != t->GetWidth())
        d.n("Visualization|Width", t->GetVisualizationWidth());
    if constexpr (requires { t->GenerateCharacteristicPlots(""); }) {
        const fs::path work = fs::path("work") / std::to_string(i);
        fs::create_directories(work / "plots");
        const fs::path back = fs::current_path();
        fs::current_path(work);
        // ChTMsimpleTire::WritePlots reads the slip and wheel speeds of m_states, which no function sets before the
        // first Synchronize (ChTMsimpleTire.cpp:280). The files are those of a wheel at rest.
        if constexpr (std::is_base_of_v<ChTMsimpleTire, Tire>)
            t->m_states.vsx = t->m_states.omega = 0;
        t->GenerateCharacteristicPlots("plots");
        std::vector<fs::path> files;
        for (auto& e : fs::recursive_directory_iterator("."))
            if (e.is_regular_file())
                files.push_back(e.path().lexically_normal());
        if (files.size() != 1)
            throw std::runtime_error(name + ": not one plot file");
        const std::string path = files[0].string();
        plots << i << ',' << path << '\n';
        std::ifstream in(path);
        for (std::string line; std::getline(in, line);)
            plots << i << ',' << line << '\n';
        fs::current_path(back);
        // "plots" + prefix + "Tire.gpl"; the directory name needs a separator.
        const std::string prefix = path.substr(5, path.size() - 5 - 8);
        const bool separated = prefix[0] == '/';
        d.s("Characteristic Plots|Title", title);
        d.s("Characteristic Plots|File Name", separated ? prefix : "/" + prefix);
        if (!separated)
            d.compiled_s("Characteristic Plots|File Name", prefix);
    }
    d.tsv(table);
    tirevisual::records(i, make, wheel, [](ChTire&) {
        return std::pair<std::string, std::string>(Tire::m_meshFile_left, Tire::m_meshFile_right);
    });
}

template <class Wheel>
static void rim(std::ostream& o, int index) {
    for (int side = 0; side < 2; side++)
        for (double offset : {0.0, 0.1, -0.25}) {
            ChSystemNSC sys;
            auto spindle = chrono_types::make_shared<ChSpindle>();
            sys.AddBody(spindle);
            Wheel wheel("Wheel");
            wheel.Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
            o << index << ',' << side << ',' << offset;
            if (auto model = spindle->GetCollisionModel())
                for (const auto& s : model->GetShapeInstances()) {
                    auto& c = dynamic_cast<ChCollisionShapeCylinder&>(*s.shape);
                    const auto& p = s.frame.GetPos();
                    const auto& q = s.frame.GetRot();
                    o << ',' << c.GetRadius() << ',' << c.GetHeight() << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
                      << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                }
            o << '\n';
        }
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    SetChronoDataPath(std::string(argv[1]) + "/data/");
    table.open(argv[2] + std::string("/tire-visual.tsv"));
    plots.open(argv[2] + std::string("/models-tire-plots.csv"));
    std::cout << std::setprecision(17);
    using GW = generic::Generic_Wheel;
    using FW = feda::FEDA_Wheel;
    const std::string g = "37x12.5x16.5", f = "365_65_R20_60psi";
    tire<GW>("generic", "Generic_FialaTire", "", [] { return chrono_types::make_shared<generic::Generic_FialaTire>("Tire"); });
    tire<GW>("generic", "Generic_Pac02Tire", "", [] { return chrono_types::make_shared<generic::Generic_Pac02Tire>("Tire"); });
    tire<GW>("generic", "Generic_Pac89Tire", "", [] { return chrono_types::make_shared<generic::Generic_Pac89Tire>("Tire"); });
    tire<GW>("generic", "Generic_TMeasyTire", g, [] { return chrono_types::make_shared<generic::Generic_TMeasyTire>("Tire"); });
    tire<GW>("generic", "Generic_TMsimpleTire", g, [] { return chrono_types::make_shared<generic::Generic_TMsimpleTire>("Tire"); });
    tire<FW>("feda", "FEDA_Pac02Tire", "", [] { return chrono_types::make_shared<feda::FEDA_Pac02Tire>("Tire"); });
    tire<FW>("feda", "FEDA_TMeasyTire", f, [] { return chrono_types::make_shared<feda::FEDA_TMeasyTire>("Tire"); });
    tire<FW>("feda", "FEDA_TMsimpleTire", f, [] { return chrono_types::make_shared<feda::FEDA_TMsimpleTire>("Tire"); });
    std::ofstream rims(argv[2] + std::string("/models-rim-shape.csv"));
    rims << std::setprecision(17);
    rim<GW>(rims, 0);
    rim<FW>(rims, 1);
    // The rim mesh of the wheel; Generic_Wheel has none.
    modeldoc::Doc rim;
    rim.vehicle = "feda", rim.name = "FEDA_Wheel";
    rim.s("Visualization|Mesh Filename", FW("Wheel").GetMeshFilename());
    rim.tsv(table);
    if (!GW("Wheel").GetMeshFilename().empty() || !table || !plots || !rims)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++20 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS \
    -I"$here" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$models/feda/FEDA_Pac02Tire.cpp" "$models/feda/FEDA_TMeasyTire.cpp" "$models/feda/FEDA_TMsimpleTire.cpp" \
    "$models/feda/FEDA_Wheel.cpp" "$models/generic/Generic_Wheel.cpp" "$models/generic/tire/Generic_FialaTire.cpp" \
    "$models/generic/tire/Generic_Pac02Tire.cpp" "$models/generic/tire/Generic_Pac89Tire.cpp" \
    "$models/generic/tire/Generic_TMeasyTire.cpp" "$models/generic/tire/Generic_TMsimpleTire.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
cd "$tmp"
"$tmp/reference" "$root" "$out" | grep -E "^[01],[0-9]" > "$out/models-tire-visual.csv"
