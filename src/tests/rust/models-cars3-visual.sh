#!/usr/bin/env bash
# Usage: bash models-cars3-visual.sh BUILD OUT
# The visualization assets and the characteristic plots of the tire classes of
# the HMMWV, Sedan, BMW E90, ARTcar, G500, Gator, Cherokee, CityBus and MAN models
# and of the two ARTcar wheels, from the compiled classes. Writes into OUT:
#  - cars3-visual.tsv: the keys "Visualization|..." of each tire class (mesh
#    files; the width where the class does not return its tire width) and the
#    port keys "Characteristic Plots|Title" (the title that
#    GenerateCharacteristicPlots passes to WritePlots) and "Characteristic
#    Plots|File Name" (the text that it puts between its folder argument and
#    the part name; where the class leaves out the separator, the key has one
#    and a row of kind S holds the compiled text), then ARTcar_WheelLeft and ARTcar_WheelRight as
#    Wheel descriptions with their mesh, the port key "Visualization|Mesh Name"
#    (GetMeshName) and "Visualization|Mesh In Spindle Axes" (0 or 1): their mesh takes
#    neither the wheel offset nor the half turn of ChWheel. This is
#    rust/src/vehicle_models/cars3-visual.tsv (columns: models-doc.h).
#  - visual.csv, no header, 17 significant digits:
#    0, class, GetVisualizationWidth (GetWidth of a rigid tire), GetRadius [m];
#    1, class, wheel offset (0, 0.1 m), side (0 left, 1 right), visualization
#      type (0 NONE, 1 PRIMITIVES, 2 MESH, 3 COLLISION), GetMeshFilename index
#      (-1 empty, 0 the left file, 1 the right file; 0 where both are one
#      file), shape count, then the shape: kind (0 cylinder, 1 triangle mesh),
#      frame position (3) and quaternion (e0..e3), cylinder radius and height
#      (0 for a mesh), then the shape count after RemoveVisualizationAssets;
#      a row without a shape has zeros in place of the shape;
#    2, wheel (0 ARTcar_WheelLeft, 1 ARTcar_WheelRight), offset, side, type,
#      0 when the mesh shape carries GetMeshName (-1 without a mesh), and
#      the shape as record 1;
#    3, TMeasy class, axis (0 longitudinal, 1 lateral), slip, steady force [N]
#      at the nominal load and at twice that load, from InterpL, InterpQ and
#      tmxy_combined of ChTMeasyTire: the curves that WritePlots describes and
#      does not write;
#    4, wheel (0 HMMWV_Wheel, 1 Cherokee_Wheel), offset, side and the collision
#      cylinder that Construct adds to the spindle: radius and height [m],
#      position (3) and quaternion.
#    Classes, in this order: HMMWV_TMeasyTire, HMMWV_TMsimpleTire,
#    HMMWV_FialaTire, HMMWV_Pac89Tire, HMMWV_Pac02Tire, Sedan_TMeasyTire,
#    Sedan_TMsimpleTire, Sedan_Pac02Tire, BMW_E90_TMeasyTireFront,
#    BMW_E90_TMeasyTireRear, BMW_E90_TMsimpleTireFront,
#    BMW_E90_TMsimpleTireRear, ARTcar_TMeasyTire, ARTcar_RigidTire,
#    G500_TMeasyTireFront, G500_TMeasyTireRear, Gator_TMeasyTire_Front,
#    Gator_TMeasyTire_Rear, Cherokee_TMeasyTire, CityBus_TMeasyTire,
#    CityBus_Pac02Tire, MAN_TMeasyTire, MAN_TMsimpleTire.
#  - meshes.txt: GetMeshFilename of each tire class (left, right) and GetMeshFile
#    and GetMeshName of each ARTcar wheel, after the class name.
#  - plots.txt: for each TMsimple and TMeasy class "== CLASS", the path of the
#    plot file with the folder argument written as DIR and the part name as
#    NAME, and the text of the file. The slip velocity and the spin that
#    ChTMsimpleTire does not initialize are set to 0 first, as tire-queries.sh
#    does.
# The program defines ChTMeasyTire::WritePlots and ChTMsimpleTire::WritePlots
# in front of those of the shared library, to see their arguments, and calls
# the library's function from there.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-cars3-visual.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <dlfcn.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>

#include "models-doc.h"

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"
#include "chrono_models/vehicle/artcar/ARTcar_RigidTire.h"
#include "chrono_models/vehicle/artcar/ARTcar_TMeasyTire.h"
#include "chrono_models/vehicle/artcar/ARTcar_Wheel.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMeasyTireFront.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMeasyTireRear.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireFront.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireRear.h"
#include "chrono_models/vehicle/citybus/CityBus_Pac02Tire.h"
#include "chrono_models/vehicle/citybus/CityBus_TMeasyTire.h"
#include "chrono_models/vehicle/gator/Gator_TMeasyTire.h"
#include "chrono_models/vehicle/gclass/G500_TMeasyTire.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Wheel.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_FialaTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac02Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac89Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMeasyTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.h"
#include "chrono_models/vehicle/jeep/Cherokee_TMeasyTire.h"
#include "chrono_models/vehicle/jeep/Cherokee_Wheel.h"
#include "chrono_models/vehicle/man/tire/MAN_TMeasyTire.h"
#include "chrono_models/vehicle/man/tire/MAN_TMsimpleTire.h"
#include "chrono_models/vehicle/sedan/Sedan_Pac02Tire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMeasyTire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMsimpleTire.h"

using namespace chrono;
using namespace chrono::vehicle;
namespace fs = std::filesystem;

// The arguments of the last WritePlots call.
static std::string plot_file, plot_title;

template <class T>
static void library_plots(T* tire, const char* symbol, const std::string& file, const std::string& title) {
    plot_file = file;
    plot_title = title;
    using F = void (*)(T*, const std::string&, const std::string&);
    auto f = reinterpret_cast<F>(dlsym(RTLD_NEXT, symbol));
    if (!f)
        throw std::runtime_error("no WritePlots in the library");
    f(tire, file, title);
}
void ChTMeasyTire::WritePlots(const std::string& file, const std::string& title) {
    library_plots(this, "_ZN6chrono7vehicle12ChTMeasyTire10WritePlotsERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEES9_",
                  file, title);
}
void ChTMsimpleTire::WritePlots(const std::string& file, const std::string& title) {
    library_plots(this, "_ZN6chrono7vehicle14ChTMsimpleTire10WritePlotsERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEES9_",
                  file, title);
}

struct Entry {
    std::string vehicle, name;
    std::function<std::shared_ptr<ChTire>()> make;
    std::function<double(ChTire&)> width;
    std::function<void(ChTire&, const std::string&)> plots;
};

template <class T>
static Entry tire(const char* vehicle, const char* name) {
    Entry e{vehicle, name, [name] { return chrono_types::make_shared<T>(name); }, {}, {}};
    if constexpr (std::is_base_of_v<ChForceElementTire, T>)
        e.width = [](ChTire& t) { return static_cast<T&>(t).GetVisualizationWidth(); };
    else
        e.width = [](ChTire& t) { return t.GetWidth(); };
    if constexpr (std::is_base_of_v<ChTMeasyTire, T> || std::is_base_of_v<ChTMsimpleTire, T>)
        e.plots = [](ChTire& t, const std::string& d) { static_cast<T&>(t).GenerateCharacteristicPlots(d); };
    return e;
}

static void shapes(std::ostream& o, ChBody& spindle) {
    auto model = spindle.GetVisualModel();
    size_t n = model ? model->GetShapeInstances().size() : 0;
    o << ',' << n;
    if (n > 1)
        throw std::runtime_error("more than one shape");
    if (n == 0) {
        o << ",0,0,0,0,0,0,0,0,0,0";
        return;
    }
    const auto& s = model->GetShapeInstances()[0];
    auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
    o << ',' << (cyl ? 0 : 1);
    for (int k = 0; k < 3; k++)
        o << ',' << s.frame.GetPos()[k];
    for (int k = 0; k < 4; k++)
        o << ',' << s.frame.GetRot()[k];
    o << ',' << (cyl ? cyl->GetRadius() : 0) << ',' << (cyl ? cyl->GetHeight() : 0);
}
static size_t count(ChBody& spindle) {
    return spindle.GetVisualModel() ? spindle.GetVisualModel()->GetShapeInstances().size() : 0;
}

int main(int, char** argv) {
    const std::string dir = argv[1], data = std::string(argv[2]) + "/data/", tmp = argv[3];
    SetChronoDataPath(data);
    SetVehicleDataPath(data + "vehicle/");
    const std::string root = GetVehicleDataFile("");
    // A name inside of the vehicle data folder. The tires keep this name; a wheel can return the whole path.
    auto relative = [&](const std::string& f) {
        const std::string name = f.compare(0, root.size(), root) == 0 ? f.substr(root.size()) : f;
        if (!fs::exists(root + name))
            throw std::runtime_error("mesh outside of the vehicle data: " + f);
        return name;
    };
    std::ofstream csv(dir + "/visual.csv"), table(dir + "/cars3-visual.tsv"), plots(dir + "/plots.txt"), meshes(dir + "/meshes.txt");
    csv << std::setprecision(17);
    const std::vector<Entry> list = {
        tire<hmmwv::HMMWV_TMeasyTire>("hmmwv", "HMMWV_TMeasyTire"),
        tire<hmmwv::HMMWV_TMsimpleTire>("hmmwv", "HMMWV_TMsimpleTire"),
        tire<hmmwv::HMMWV_FialaTire>("hmmwv", "HMMWV_FialaTire"),
        tire<hmmwv::HMMWV_Pac89Tire>("hmmwv", "HMMWV_Pac89Tire"),
        tire<hmmwv::HMMWV_Pac02Tire>("hmmwv", "HMMWV_Pac02Tire"),
        tire<sedan::Sedan_TMeasyTire>("sedan", "Sedan_TMeasyTire"),
        tire<sedan::Sedan_TMsimpleTire>("sedan", "Sedan_TMsimpleTire"),
        tire<sedan::Sedan_Pac02Tire>("sedan", "Sedan_Pac02Tire"),
        tire<bmw::BMW_E90_TMeasyTireFront>("bmw", "BMW_E90_TMeasyTireFront"),
        tire<bmw::BMW_E90_TMeasyTireRear>("bmw", "BMW_E90_TMeasyTireRear"),
        tire<bmw::BMW_E90_TMsimpleTireFront>("bmw", "BMW_E90_TMsimpleTireFront"),
        tire<bmw::BMW_E90_TMsimpleTireRear>("bmw", "BMW_E90_TMsimpleTireRear"),
        tire<artcar::ARTcar_TMeasyTire>("artcar", "ARTcar_TMeasyTire"),
        tire<artcar::ARTcar_RigidTire>("artcar", "ARTcar_RigidTire"),
        tire<gclass::G500_TMeasyTireFront>("gclass", "G500_TMeasyTireFront"),
        tire<gclass::G500_TMeasyTireRear>("gclass", "G500_TMeasyTireRear"),
        tire<gator::Gator_TMeasyTire_Front>("gator", "Gator_TMeasyTire_Front"),
        tire<gator::Gator_TMeasyTire_Rear>("gator", "Gator_TMeasyTire_Rear"),
        tire<jeep::Cherokee_TMeasyTire>("jeep", "Cherokee_TMeasyTire"),
        tire<citybus::CityBus_TMeasyTire>("citybus", "CityBus_TMeasyTire"),
        tire<citybus::CityBus_Pac02Tire>("citybus", "CityBus_Pac02Tire"),
        tire<man::MAN_TMeasyTire>("man", "MAN_TMeasyTire"),
        tire<man::MAN_TMsimpleTire>("man", "MAN_TMsimpleTire"),
    };
    const VisualizationType types[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH,
                                       VisualizationType::COLLISION};
    auto spindle_in = [](ChSystem& sys) {
        auto spindle = chrono_types::make_shared<ChSpindle>();
        sys.AddBody(spindle);
        return spindle;
    };
    auto mount = [&](ChSystem& sys, const Entry& e, int side, double offset) {
        auto spindle = spindle_in(sys);
        auto wheel = chrono_types::make_shared<Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
        auto t = e.make();
        wheel->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
        wheel->SetTire(t);
        t->Initialize(wheel);
        return std::make_pair(spindle, t);
    };
    for (size_t i = 0; i < list.size(); i++) {
        const auto& e = list[i];
        std::string files[2];
        for (int side = 0; side < 2; side++) {
            ChSystemNSC sys;
            auto [spindle, t] = mount(sys, e, side, 0);
            t->AddVisualizationAssets(VisualizationType::MESH);
            files[side] = relative(t->GetMeshFilename());
        }
        meshes << e.name << ' ' << files[0] << ' ' << files[1] << '\n';
        modeldoc::Doc doc{e.vehicle, e.name, {}};
        doc.s("Visualization|Mesh Filename Left", files[0]);
        doc.s("Visualization|Mesh Filename Right", files[1]);
        {
            ChSystemNSC sys;
            auto [spindle, t] = mount(sys, e, 0, 0);
            const double w = e.width(*t);
            csv << 0 << ',' << i << ',' << w << ',' << t->GetRadius() << '\n';
            if (w != t->GetWidth())
                doc.n("Visualization|Width", w);
            if (e.plots) {
                const std::string sub = tmp + "/" + e.name;
                fs::create_directories(sub);
                // ChTMsimpleTire does not initialize these two, and with other values its forces at zero slip are 0/0.
                if (auto simple = std::dynamic_pointer_cast<ChTMsimpleTire>(t))
                    simple->m_states.vsx = simple->m_states.omega = 0;
                e.plots(*t, sub);
                const std::string end = e.name + ".gpl";
                if (plot_file.compare(0, sub.size(), sub) != 0 ||
                    plot_file.compare(plot_file.size() - end.size(), end.size(), end) != 0)
                    throw std::runtime_error("unexpected plot file " + plot_file);
                const std::string mark = plot_file.substr(sub.size(), plot_file.size() - sub.size() - end.size());
                const bool separated = !mark.empty() && mark[0] == '/';
                doc.s("Characteristic Plots|Title", plot_title);
                doc.s("Characteristic Plots|File Name", separated ? mark : "/" + mark);
                if (!separated)
                    doc.compiled_s("Characteristic Plots|File Name", mark);
                std::ifstream in(plot_file);
                std::stringstream text;
                text << in.rdbuf();
                plots << "== " << e.name << "\nDIR" << mark << "NAME.gpl\n" << text.str();
            }
            if (auto tm = std::dynamic_pointer_cast<ChTMeasyTire>(t)) {
                auto& p = tm->m_par;
                auto& s = tm->m_states;
                for (int axis = 0; axis < 2; axis++)
                    for (int k = 0; k <= 20; k++) {
                        const double slip = k / 20.;
                        csv << 3 << ',' << i << ',' << axis << ',' << slip;
                        for (double q : {1., 2.}) {
                            s.q = q;
                            double f, fos;
                            if (axis == 0)
                                tm->tmxy_combined(f, fos, slip, tm->InterpQ(p.dfx0_pn, p.dfx0_p2n), tm->InterpL(p.sxm_pn, p.sxm_p2n),
                                                  tm->InterpQ(p.fxm_pn, p.fxm_p2n), tm->InterpL(p.sxs_pn, p.sxs_p2n),
                                                  tm->InterpQ(p.fxs_pn, p.fxs_p2n));
                            else
                                tm->tmxy_combined(f, fos, slip, tm->InterpQ(p.dfy0_pn, p.dfy0_p2n), tm->InterpL(p.sym_pn, p.sym_p2n),
                                                  tm->InterpQ(p.fym_pn, p.fym_p2n), tm->InterpL(p.sys_pn, p.sys_p2n),
                                                  tm->InterpQ(p.fys_pn, p.fys_p2n));
                            csv << ',' << f;
                        }
                        csv << '\n';
                    }
            }
        }
        doc.tsv(table);
        for (double offset : {0.0, 0.1})
            for (int side = 0; side < 2; side++)
                for (auto vis : types) {
                    ChSystemNSC sys;
                    auto [spindle, t] = mount(sys, e, side, offset);
                    t->AddVisualizationAssets(vis);
                    const std::string f = t->GetMeshFilename();
                    const int index = f.empty() ? -1 : relative(f) == files[0] ? 0 : relative(f) == files[1] ? 1 : 2;
                    csv << 1 << ',' << i << ',' << offset << ',' << side << ',' << int(vis) << ',' << index;
                    shapes(csv, *spindle);
                    t->RemoveVisualizationAssets();
                    csv << ',' << count(*spindle) << '\n';
                }
    }
    for (int w = 0; w < 2; w++) {
        auto make = [w]() -> std::shared_ptr<artcar::ARTcar_Wheel> {
            if (w == 0)
                return chrono_types::make_shared<artcar::ARTcar_WheelLeft>("ARTcar_WheelLeft");
            return chrono_types::make_shared<artcar::ARTcar_WheelRight>("ARTcar_WheelRight");
        };
        auto wheel = make();
        meshes << wheel->GetName() << ' ' << relative(wheel->GetMeshFile()) << ' ' << wheel->GetMeshName() << '\n';
        modeldoc::Doc doc{"artcar", wheel->GetName(), {}};
        doc.s("Name", wheel->GetName());
        doc.s("Type", "Wheel");
        doc.s("Template", "Wheel");
        doc.n("Mass", wheel->GetWheelMass());
        doc.v3("Inertia", wheel->GetWheelInertia());
        doc.n("Visualization|Radius", wheel->GetRadius());
        doc.n("Visualization|Width", wheel->GetWidth());
        doc.s("Visualization|Mesh Filename", relative(wheel->GetMeshFile()));
        doc.s("Visualization|Mesh Name", wheel->GetMeshName());
        bool own_axes = true;
        for (double offset : {0.0, 0.1})
            for (int side = 0; side < 2; side++)
                for (auto vis : types) {
                    ChSystemNSC sys;
                    auto spindle = spindle_in(sys);
                    auto x = make();
                    x->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
                    x->AddVisualizationAssets(vis);
                    int named = -1;
                    if (count(*spindle) == 1) {
                        const auto& s = spindle->GetVisualModel()->GetShapeInstances()[0];
                        if (auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape)) {
                            named = mesh->GetName() == x->GetMeshName() ? 0 : 1;
                            own_axes = own_axes && s.frame.GetPos() == VNULL && s.frame.GetRot() == QUNIT;
                        }
                    }
                    csv << 2 << ',' << w << ',' << offset << ',' << side << ',' << int(vis) << ',' << named;
                    shapes(csv, *spindle);
                    x->RemoveVisualizationAssets();
                    csv << ',' << count(*spindle) << '\n';
                }
        doc.n("Visualization|Mesh In Spindle Axes", own_axes);
        doc.tsv(table);
    }
    for (int w = 0; w < 2; w++)
        for (double offset : {0.0, 0.1, -0.25})
            for (int side = 0; side < 2; side++) {
                ChSystemNSC sys;
                auto spindle = spindle_in(sys);
                std::shared_ptr<ChWheel> wheel;
                if (w == 0)
                    wheel = chrono_types::make_shared<hmmwv::HMMWV_Wheel>("Wheel");
                else
                    wheel = chrono_types::make_shared<jeep::Cherokee_Wheel>("Wheel");
                wheel->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
                const auto& added = spindle->GetCollisionModel()->GetShapeInstances();
                if (added.size() != 1)
                    throw std::runtime_error("not one rim shape");
                auto& c = dynamic_cast<ChCollisionShapeCylinder&>(*added[0].shape);
                const auto& p = added[0].frame.GetPos();
                const auto& q = added[0].frame.GetRot();
                csv << 4 << ',' << w << ',' << offset << ',' << side;
                for (double v : {c.GetRadius(), c.GetHeight(), p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3()})
                    csv << ',' << v;
                csv << '\n';
            }
    if (!csv || !table || !plots || !meshes)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_{TMeasyTire,RigidTire,Wheel} \
    bmw/BMW_E90_{TMeasyTireFront,TMeasyTireRear,TMsimpleTireFront,TMsimpleTireRear} \
    citybus/CityBus_{TMeasy,Pac02}Tire gator/Gator_TMeasyTire gclass/G500_TMeasyTire \
    hmmwv/HMMWV_Wheel hmmwv/tire/HMMWV_{Fiala,TMeasy,TMsimple,Pac89,Pac02}Tire jeep/Cherokee_{TMeasyTire,Wheel} \
    man/tire/MAN_{TMeasy,TMsimple}Tire sedan/Sedan_{TMeasy,TMsimple,Pac02}Tire; do
    sources+=("$models/$class.cpp")
done
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS
    -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
printf '%s\n' "$tmp/reference.cpp" "${sources[@]}" |
    xargs -P 4 -I{} sh -c 'out=$1/$(basename "$2" .cpp).o; shift 2; exec "$@" -o "$out"' _ "$tmp" {} \
        "${CXX:-$compiler}" "${flags[@]}" -c {}
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -ldl \
    -o "$tmp/reference"
"$tmp/reference" "$out" "$root" "$tmp/plots" > "$tmp/log"
