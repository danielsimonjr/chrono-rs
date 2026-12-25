#!/usr/bin/env bash
# Usage: bash src/tests/rust/models-tire-output.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The visualization and plot output of the tire classes of the Duro, Kraz, MTV, Unimog, UAZBUS and mrole models of
# chrono_models/vehicle, constructed and mounted on a spindle. Writes into OUT:
#  - trucks-visual.tsv: the table rust/src/vehicle_models/trucks-visual.tsv (vehicle, class, key, kind, value): the mesh
#    files of AddVisualizationAssets(MESH), GetVisualizationWidth [m] where it is not the tire width, the contact mesh
#    and sphere sweep radius [m] of the rigid tires built with use_mesh, and the file name and title of
#    GenerateCharacteristicPlots.
#  - visual.csv (headerless, 17 significant digits), record 0, one per tire: 0, tire index, GetVisualizationWidth
#    (GetWidth of a rigid tire) [m], GetRadius [m]. Record 1, one per tire, use_mesh (0 or 1, 1 for rigid tires
#    only), wheel offset (0, 0.1 m), side (0 left, 1 right) and visualization type (0 NONE, 1 PRIMITIVES, 2 MESH, 3
#    COLLISION): 1, tire, use_mesh, offset, side, type, 1 when GetMeshFilename names a file, shape count, then for a
#    shape its kind (0 cylinder, 1 triangle mesh), frame position (3) and quaternion (e0..e3) and the cylinder
#    radius and height [m] (0 for a mesh), and the shape count after RemoveVisualizationAssets.
#  - plots.txt: per tire with GenerateCharacteristicPlots a line "== class file" with the name of the file that the
#    method wrote for the part name "FL", then the text of that file.
# The program reads private members, so it is built with -fno-access-control; the tire sources are compiled here.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tire-output.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir "$tmp/plots"
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <string>

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_models/vehicle/duro/Duro_RigidTire.h"
#include "chrono_models/vehicle/duro/Duro_TMeasyTire.h"
#include "chrono_models/vehicle/duro/Duro_TMsimpleTire.h"
#include "chrono_models/vehicle/duro/Duro_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Tire.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Tire.h"
#include "chrono_models/vehicle/mrole/mrole_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_TMeasyTire.h"
#include "chrono_models/vehicle/mtv/FMTV_RigidTire.h"
#include "chrono_models/vehicle/mtv/FMTV_TMeasyTire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Pac02Tire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_RigidTire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_TMeasyTire.h"
#include "chrono_models/vehicle/unimog/U401_FialaTire.h"
#include "chrono_models/vehicle/unimog/U401_RigidTire.h"
#include "chrono_models/vehicle/unimog/U401_TMeasyTire.h"
#include "chrono_models/vehicle/unimog/U401_TMsimpleTire.h"

using namespace chrono;
using namespace chrono::vehicle;

static FILE *table, *csv, *plots;
static std::string plot_dir;
static int index_ = 0;

static void row(const char* vehicle, const char* name, const char* key, char kind, const std::string& value) {
    std::fprintf(table, "%s\t%s\t%s\t%c\t%s\n", vehicle, name, key, kind, value.c_str());
}

static std::string number(double v) {
    char text[40];
    std::snprintf(text, sizeof text, "%.17g", v);
    return text;
}

// Path of a data file relative to data/vehicle, as the class names it.
static std::string relative(const std::string& path) {
    const std::string& root = GetVehicleDataPath();
    return path.rfind(root, 0) == 0 ? path.substr(root.size()) : path;
}

template <class T, class = void>
struct SideMeshes {
    static std::pair<std::string, std::string> get() { return {T::m_meshFile, T::m_meshFile}; }
};
template <class T>
struct SideMeshes<T, std::void_t<decltype(T::m_meshFile_left)>> {
    static std::pair<std::string, std::string> get() { return {T::m_meshFile_left, T::m_meshFile_right}; }
};

template <class T>
static std::shared_ptr<T> make(bool use_mesh) {
    if constexpr (std::is_base_of_v<ChRigidTire, T>)
        return chrono_types::make_shared<T>("FL", use_mesh);
    else
        return chrono_types::make_shared<T>("FL");
}

template <class T, class = void>
struct Plots {
    static void write(T&, const char*, const char*) {}
};
template <class T>
struct Plots<T, std::void_t<decltype(std::declval<T&>().GenerateCharacteristicPlots(""))>> {
    static void write(T& tire, const char* vehicle, const char* name) {
        std::string dir = plot_dir + "/" + name;
        std::filesystem::create_directory(dir);
        // The slip velocity and wheel speed that TMcombinedForces tests have no value before the first Synchronize:
        // give the tire at standstill.
        if constexpr (std::is_base_of_v<ChTMsimpleTire, T>)
            tire.m_states.vsx = tire.m_states.omega = 0;
        tire.GenerateCharacteristicPlots(dir);
        for (const auto& e : std::filesystem::directory_iterator(dir)) {
            std::string file = e.path().filename().string();
            std::ifstream in(e.path(), std::ios::binary);
            std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            std::fprintf(plots, "== %s %s\n%s", name, file.c_str(), text.c_str());
            // The part name FL ends the stem of the file.
            row(vehicle, name, "Characteristic Plots|File Name", 's', "/" + file.substr(0, file.size() - 6));
        }
    }
};

template <class T>
static void tire(const char* vehicle, const char* name, const char* title) {
    constexpr bool rigid = std::is_base_of_v<ChRigidTire, T>;
    auto [left, right] = SideMeshes<T>::get();
    row(vehicle, name, "Visualization|Mesh Filename Left", 's', left);
    row(vehicle, name, "Visualization|Mesh Filename Right", 's', right);
    for (int use_mesh = 0; use_mesh <= (rigid ? 1 : 0); use_mesh++)
        for (double offset : {0.0, 0.1})
            for (int side = 0; side < 2; side++)
                for (int vis = 0; vis < 4; vis++) {
                    ChSystemNSC sys;
                    auto spindle = chrono_types::make_shared<ChSpindle>();
                    sys.AddBody(spindle);
                    auto wheel = chrono_types::make_shared<duro::Duro_Wheel>("Wheel");
                    auto t = make<T>(use_mesh != 0);
                    wheel->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
                    wheel->SetTire(t);
                    t->Initialize(wheel);
                    if (use_mesh == 0 && offset == 0 && side == 0 && vis == 0) {
                        double width = t->GetWidth();
                        if constexpr (!rigid) {
                            width = t->GetVisualizationWidth();
                            if (width != t->GetWidth())
                                row(vehicle, name, "Visualization|Width", 'n', number(width));
                        }
                        std::fprintf(csv, "0,%d,%.17g,%.17g\n", index_, width, t->GetRadius());
                        Plots<T>::write(*t, vehicle, name);
                        if (*title)
                            row(vehicle, name, "Characteristic Plots|Title", 's', title);
                    }
                    if constexpr (rigid)
                        if (use_mesh == 1 && offset == 0 && side == 0 && vis == 0) {
                            row(vehicle, name, "Optional Contact Mesh|Mesh Filename", 's', relative(t->m_contact_meshFile));
                            row(vehicle, name, "Optional Contact Mesh|Sweep Sphere Radius", 'n', number(t->m_sweep_sphere_radius));
                        }
                    t->AddVisualizationAssets(static_cast<VisualizationType>(vis));
                    const std::string mesh = t->GetMeshFilename();
                    std::fprintf(csv, "1,%d,%d,%.17g,%d,%d,%d", index_, use_mesh, offset, side, vis, mesh.empty() ? 0 : 1);
                    auto model = spindle->GetVisualModel();
                    std::fprintf(csv, ",%d", model ? (int)model->GetShapeInstances().size() : 0);
                    if (model)
                        for (const auto& s : model->GetShapeInstances()) {
                            auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                            const auto& fr = s.frame;
                            std::fprintf(csv, ",%d", cyl ? 0 : 1);
                            for (double v : {fr.GetPos().x(), fr.GetPos().y(), fr.GetPos().z(), fr.GetRot().e0(),
                                             fr.GetRot().e1(), fr.GetRot().e2(), fr.GetRot().e3(),
                                             cyl ? cyl->GetRadius() : 0., cyl ? cyl->GetHeight() : 0.})
                                std::fprintf(csv, ",%.17g", v);
                        }
                    t->RemoveVisualizationAssets();
                    std::fprintf(csv, ",%d\n", model ? (int)model->GetShapeInstances().size() : 0);
                }
    index_++;
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/data/vehicle/");
    SetChronoDataPath(std::string(argv[2]) + "/data/");
    const std::string out = argv[1];
    plot_dir = argv[3];
    table = std::fopen((out + "/trucks-visual.tsv").c_str(), "w");
    csv = std::fopen((out + "/visual.csv").c_str(), "w");
    plots = std::fopen((out + "/plots.txt").c_str(), "w");
    // The last argument is the literal title that GenerateCharacteristicPlots passes to WritePlots; ChTMeasyTire
    // writes an empty file, so it cannot be read back.
    tire<duro::Duro_RigidTire>("duro", "Duro_RigidTire", "");
    tire<duro::Duro_TMeasyTire>("duro", "Duro_TMeasyTire", "275/80 R20 128K");
    tire<duro::Duro_TMsimpleTire>("duro", "Duro_TMsimpleTire", "275/80R20 128K");
    tire<kraz::Kraz_tractor_Tire>("kraz", "Kraz_tractor_Tire", "12R20");
    tire<kraz::Kraz_trailer_Tire>("kraz", "Kraz_trailer_Tire", "385_65R22p5");
    tire<fmtv::FMTV_RigidTire>("mtv", "FMTV_RigidTire", "");
    tire<fmtv::FMTV_TMeasyTire>("mtv", "FMTV_TMeasyTire", "395/85R20");
    tire<unimog::U401_RigidTire>("unimog", "U401_RigidTire", "");
    tire<unimog::U401_FialaTire>("unimog", "U401_FialaTire", "");
    tire<unimog::U401_TMeasyTire>("unimog", "U401_TMeasyTire", "6.5-20");
    tire<unimog::U401_TMsimpleTire>("unimog", "U401_TMsimpleTire", "6.5-20");
    tire<uaz::UAZBUS_RigidTire>("uaz", "UAZBUS_RigidTire", "");
    tire<uaz::UAZBUS_TMeasyTireFront>("uaz", "UAZBUS_TMeasyTireFront", "225/75R20");
    tire<uaz::UAZBUS_TMeasyTireRear>("uaz", "UAZBUS_TMeasyTireRear", "225/75R20");
    tire<uaz::UAZBUS_Pac02Tire>("uaz", "UAZBUS_Pac02Tire", "");
    tire<mrole::mrole_RigidTire>("mrole", "mrole_RigidTire", "");
    tire<mrole::mrole_TMeasyTire>("mrole", "mrole_TMeasyTire", "37x12.5x16.5");
    tire<mrole::mrole_TMeasyTireSoil>("mrole", "mrole_TMeasyTireSoil", "37x12.5x16.5");
    tire<mrole::mrole_TMeasyTireSand>("mrole", "mrole_TMeasyTireSand", "37x12.5x16.5");
    std::fclose(table);
    std::fclose(csv);
    std::fclose(plots);
}
CPP
models="$root/src/chrono_models/vehicle"
# One compiler process per source, as many at a time as there are processors.
export CXX_COMMAND="${CXX:-$compiler}" OBJECTS="$tmp/objects"
mkdir "$OBJECTS"
printf '%s\0' "$tmp/main.cpp" "$models"/{duro,unimog,uaz,mrole}/*Tire.cpp "$models"/duro/Duro_Wheel.cpp \
    "$models"/kraz/*Tire.cpp "$models"/mtv/FMTV_*Tire.cpp |
    xargs -0 -P "$(nproc)" -I{} sh -c 'file=$1; shift; "$CXX_COMMAND" "$@" -c "$file" -o "$OBJECTS/$(basename "$file").o"' sh {} \
        -std=c++17 -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$root/src" \
        -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
"$CXX_COMMAND" "$OBJECTS"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$out" "$root" "$tmp/plots" > /dev/null
# Every title of the table is the literal of a WritePlots call of its own class.
while IFS=$'\t' read -r vehicle class key _ title; do
    [ "$key" = "Characteristic Plots|Title" ] || continue
    awk -v m="void $class::GenerateCharacteristicPlots" -v t="\"$title\"" \
        'index($0, m) { on = 1 } on && /WritePlots/ { ok = index($0, t) > 0; exit } END { exit !ok }' \
        "$models/$vehicle"/*Tire.cpp || { echo "title of $class" >&2; exit 1; }
done < "$out/trucks-visual.tsv"
