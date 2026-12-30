#!/usr/bin/env bash
# Usage: bash vehicle-cosim-tracked-steps.sh BUILD OUT [--box-cylinder-reference|--box-cylinder|--box-cylinder-sweep|--wheel-inputs|--json|--json-inertia|--json-inertia-legacy|--mixed|--rollers|--double-pin|--double-pin-legacy|--two-connectors]
# --wheel-inputs reuses only the archived F rows as incoming terrain messages. It runs the compiled
# vehicle without resets and checks its full CSV before exporting pre-projection wheel normals.
# Each N row records the step, zero-based wheel-contact index in that step, and solver normal xyz.
# Omitted normals equal their C rows. The ordinary generator and contact report stay unchanged.
# --rollers runs one Marder JSON step with six support rollers and simple-map powertrain at Z=1 m,
# above the terrain. The S rows in vehicle-cosim-tracked-rollers.csv carry this vehicle's shafts.
# --double-pin places the JSON M113 and offsets each gear 8 mm forward and 30 mm outwards before one step.
# State 0 is the installed vehicle, 1 the displaced vehicle and 2 the result in vehicle-cosim-tracked-double-pin.csv.
# --two-connectors repeats that step with separate connector bodies and compliant pins.
# --double-pin-legacy replays the archived C++ inertia and right-arc call in vehicle-cosim-tracked-double-pin-legacy.csv.
# --box-cylinder-reference replays the same terrain messages in one executable with stock
# settings and the optional Bullet face query enabled from construction. The stock result
# must match the archive. The alternate CSV and pre-projection normals are separate outputs.
# --box-cylinder runs four isolated #621 replays with identical step 0, changing
# only body 89 orientation (rotate2) and enabling the test query from step 1 (face).
# --box-cylinder-sweep uses the actual dispatcher flag from step 1. It checks child identities and idler wrenches in
# those four cases and seven signed perturbations. I rows carry the manifold
# child indices and the witness pair on bodies 89 and 123 at label 1.
# Q gives body 89 orientation immediately before synchronizing label 1.
# Only --box-cylinder needs ELF symbol interposition. The sweep needs Python 3.8+.
# --mixed runs the same four steps with each mixed pair of stock M113 powertrain components.
# --json runs four steps of the three-file constructor, without the guide-pin displacement,
# in OUT/vehicle-cosim-tracked-json.csv. The companion vehicle-cosim-tracked-output.csv records the
# R rows with time and reference position from results.dat and the time from each frame file after Advance.
# --json-inertia and --json-inertia-legacy reproduce those four advances and write only
# vehicle-cosim-tracked-inertia[-legacy].csv: I, state n, mass, COM xyz and rotation e0..e3, inertia (row-major).
# Use --json-inertia-legacy only with a Chrono build predating the tracked inertia correction (#370).
# The other options below describe the class replay.
# BUILD as for vehicle-cosim-tracked.sh. Steps the two compiled nodes of that script on the terrain:
# ChVehicleCosimTrackedVehicleNode (ChSystemSMC, ChSolverBB with 100 iterations) with the class M113_Vehicle_SinglePin and
# the shafts powertrain of the M113, no driver (throttle 0.5), and ChVehicleCosimTerrainNodeRigid of
# data/vehicle/cosim/terrain/rigid.json with SMC. The class and not M113_Vehicle_SinglePin.json, whose right idler is 5 cm
# further back (M113_TrackAssemblySinglePin_Right.json:20). The first shoe touches a sprocket in step 23. The vehicle starts at (5, 0, Z): the patch covers x from 0 to
# its length of 20 m, and at Z the first shoes touch it. 0.5 ms, the step of demo_VEH_Cosim_TrackedVehicle, and STEPS (36)
# steps: with 1 ms the compiled vehicle diverges.
# Environment: Z (0.59) is the height of the start. MOVE=u moves each body by u units
# in the last place along each axis before step MOVE_AT (0), after its state was recorded, forward or back by a fixed
# pattern: the joints see relative positions only, so that a common move would cancel. The difference of state MOVE_AT + 1
# to the committed table, which has MOVE=0, is the sensitivity of that compiled step to rounding.
# After the last step, the sprocket gears move along their axes, the left one by 0.03 m and the right one by -0.03 m, more
# than the backlash of 0.02 m, so that the guide pins of the shoes touch them: state STEPS + 1 is state STEPS with the
# moved gears, and one step leads from it to state STEPS + 2.
# OUT/vehicle-cosim-tracked-steps.csv, headerless, 17 significant digits, rows by kind:
#   B, state n (before step n), body (sys->GetBodies() order), COM position xyz, rotation e0..e3, velocity xyz, angular
#     velocity in world axes xyz
#   C, step n, body A, body B, point on A xyz, point on B xyz, normal from A to B xyz, distance,
#     force xyz: the contacts of the step, detected and from the sprocket callbacks, in the order of the contact container
#   F, step n, track, shoe, force xyz, moment xyz: the wrench that the node received in step n, where it is not zero
#   S, state n, the speed of each shaft (sys->GetShafts() order)
#   D, state n, time, GetSprocketTorque left and right, GetOutputDriveshaftSpeed, powertrain GetOutputTorque, engine
#     GetMotorSpeed, transmission GetCurrentGear
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-tracked-steps.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/tracked.cpp" <<'CPP'
#include <mpi.h>
#if defined(CH_BOX_CYLINDER_REFERENCE) || defined(CH_BOX_CYLINDER_SWEEP)
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "BulletCollision/CollisionDispatch/cbtCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/cbtCollisionWorld.h"
#endif
#ifdef CH_BOX_CYLINDER_SWEEP
#include "chrono/collision/bullet/ChCollisionModelBullet.h"
#endif
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>
#include "chrono/solver/ChIterativeSolver.h"
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h"
#include "chrono_models/vehicle/m113/M113_Vehicle.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/m113/powertrain/M113_EngineShafts.h"
using namespace chrono;
using namespace chrono::vehicle;

#if defined(CH_BOX_CYLINDER_REFERENCE) || defined(CH_BOX_CYLINDER_SWEEP)
static void ConfigureFaceQuery(ChVehicleCosimTrackedVehicleNode& car, bool enabled) {
    auto system = car.GetVehicle()->GetSystem()->GetCollisionSystem();
    auto world = dynamic_cast<ChCollisionSystemBullet&>(*system).GetBulletCollisionWorld();
    auto& dispatcher = dynamic_cast<cbtCollisionDispatcher&>(*world->getDispatcher());
    int flags = dispatcher.getDispatcherFlags();
    if (flags & cbtCollisionDispatcher::CD_BOX_CYLINDER_FACE)
        throw std::runtime_error("Unexpected face query in default dispatcher");
    if (enabled)
        dispatcher.setDispatcherFlags(flags | cbtCollisionDispatcher::CD_BOX_CYLINDER_FACE);
}
#elif defined(CH_BOX_CYLINDER_TEST)
void EnableBoxCylinderFace(bool);
#endif

static FILE* csv = nullptr;

#ifdef CH_WHEEL_INPUTS
using Wrench = std::array<double, 6>;
static std::map<std::array<int, 3>, Wrench> loads;

static void ReadLoads(const char* path) {
    FILE* f = std::fopen(path, "r");
    if (!f)
        throw std::runtime_error("Missing terrain trace");
    char line[1024];
    while (std::fgets(line, sizeof(line), f)) {
        if (line[0] != 'F')
            continue;
        int n, side, shoe;
        Wrench v;
        if (std::sscanf(line, "F,%d,%d,%d,%lf,%lf,%lf,%lf,%lf,%lf", &n, &side, &shoe,
                        &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 9)
            throw std::runtime_error("Invalid terrain trace");
        loads[{n, side, shoe}] = v;
    }
    std::fclose(f);
}

// ChContact::Reset_cinfo retains vN for the force law, then normalizes it again
// for the contact plane. Preserve the actual inputs through the public callback.
struct WheelInputs : ChContactContainer::AddContactCallback {
    std::vector<ChCollisionInfo> contacts;
    void OnAddContact(const ChCollisionInfo& info, ChContactMaterialComposite*) override {
        contacts.push_back(info);
    }
};
#endif

static void put(const ChVector3d& v) {
    std::fprintf(csv, ",%.17g,%.17g,%.17g", v.x(), v.y(), v.z());
}

// The wrenches as the node receives them: 6 values for each shoe, the left track first.
static int receiving = -1;
static size_t shoes[2] = {0, 0};
extern "C" int MPI_Recv(void* data, int count, MPI_Datatype type, int source, int tag, MPI_Comm comm, MPI_Status* status) {
    int code = PMPI_Recv(data, count, type, source, tag, comm, status);
    if (receiving >= 0 && count == (int)(6 * (shoes[0] + shoes[1]))) {
#ifdef CH_WHEEL_INPUTS
        auto dst = static_cast<double*>(data);
        for (int side = 0; side < 2; ++side) {
            for (int i = 0; i < static_cast<int>(shoes[side]); ++i) {
                const auto& wrench = loads[{receiving, side, i}];
                dst = std::copy(wrench.begin(), wrench.end(), dst);
            }
        }
#endif
        auto f = static_cast<const double*>(data);
        for (size_t i = 0; i < shoes[0] + shoes[1]; i++, f += 6) {
            ChVector3d force(f[0], f[1], f[2]), moment(f[3], f[4], f[5]);
            if (force.Length() + moment.Length() == 0)
                continue;
            int track = i >= shoes[0];
            std::fprintf(csv, "F,%d,%d,%zu", receiving, track, track ? i - shoes[0] : i);
            put(force), put(moment);
            std::fprintf(csv, "\n");
        }
    }
    return code;
}

struct Contacts : ChContactContainer::ReportContactCallback {
    std::map<ChContactable*, int> ids;
#ifdef CH_WHEEL_INPUTS
    std::shared_ptr<WheelInputs> inputs = std::make_shared<WheelInputs>();
    FILE* normals = nullptr;
    size_t index = 0;
#endif
    int step = 0;
    virtual bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double,
                                 const ChVector3d& force, const ChVector3d& torque, ChContactable* a, ChContactable* b, int) override {
#ifdef CH_BOX_CYLINDER_SWEEP
        // The default SMC law supplies only a force. The sweep takes its moment about the idler COM.
        if (step == 1 && (ids.at(a) == 89 || ids.at(b) == 89) && torque != VNULL)
            throw std::runtime_error("Unexpected SMC contact couple");
#endif
#ifdef CH_WHEEL_INPUTS
        if (ids.at(a) != 1 && ids.at(a) != 77 && ids.at(b) != 1 && ids.at(b) != 77) {
            const auto& info = inputs->contacts.at(index);
            if (info.vpA != pA || info.vpB != pB || info.distance != distance)
                throw std::runtime_error("Unexpected wheel contact order");
            auto n = info.vN;
            if (n != plane.GetAxisX())
                std::fprintf(normals, "N,%d,%zu,%.17g,%.17g,%.17g\n", step, index, n.x(), n.y(), n.z());
            ++index;
        }
#endif
        std::fprintf(csv, "C,%d,%d,%d", step, ids.at(a), ids.at(b));
        put(pA), put(pB), put(plane.GetAxisX());
        std::fprintf(csv, ",%.17g", distance);
        put(plane * force);
        std::fprintf(csv, "\n");
        return true;
    }
};

#ifdef CH_BOX_CYLINDER_SWEEP
// The two wheels share a shape. Only the manifold distinguishes their child indices.
// Inspect the solver's points without refreshing the persistent manifold.
static void idler_points(ChSystem& sys) {
    auto& system = dynamic_cast<ChCollisionSystemBullet&>(*sys.GetCollisionSystem());
    auto dispatcher = system.GetBulletCollisionWorld()->getDispatcher();
    auto model = [&sys](int id) {
        auto impl = sys.GetBodies().at(id)->GetCollisionModel()->GetImplementation();
        auto ptr = dynamic_cast<ChCollisionModelBullet*>(impl);
        if (!ptr)
            throw std::runtime_error("Missing Bullet collision model");
        return ptr;
    };
    auto wheel = model(89);
    auto shoe = model(123);
    for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
        auto m = dispatcher->getManifoldByIndexInternal(i);
        if (m->getBody0()->getUserPointer() != wheel || m->getBody1()->getUserPointer() != shoe)
            continue;
        for (int j = 0; j < m->getNumContacts(); ++j) {
            const auto& pt = m->getContactPoint(j);
            const auto& a = pt.getPositionWorldOnA();
            const auto& b = pt.getPositionWorldOnB();
            std::fprintf(csv, "I,1,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", pt.m_index0, pt.m_index1,
                         a.x(), a.y(), a.z(), b.x(), b.y(), b.z());
        }
    }
}
#endif

static void state(ChTrackedVehicle& v, int n) {
#ifdef CH_TRACKED_INERTIA
    std::fprintf(csv, "I,%d,%.17g", n, v.GetMass());
    put(v.GetCOMFrame().GetPos());
    const auto qcom = v.GetCOMFrame().GetRot();
    std::fprintf(csv, ",%.17g,%.17g,%.17g,%.17g", qcom.e0(), qcom.e1(), qcom.e2(), qcom.e3());
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            std::fprintf(csv, ",%.17g", v.GetInertia()(r, c));
    std::fprintf(csv, "\n");
#endif
    auto sys = v.GetSystem();
    int i = 0;
    for (auto& b : sys->GetBodies()) {
        const auto& q = b->GetRot();
        std::fprintf(csv, "B,%d,%d", n, i++);
        put(b->GetPos());
        std::fprintf(csv, ",%.17g,%.17g,%.17g,%.17g", q.e0(), q.e1(), q.e2(), q.e3());
        put(b->GetPosDt()), put(b->GetAngVelParent());
        std::fprintf(csv, "\n");
    }
    std::fprintf(csv, "S,%d", n);
    for (auto& s : sys->GetShafts())
        std::fprintf(csv, ",%.17g", s->GetPosDt());
    auto line = v.GetDriveline();
    std::fprintf(csv, "\nD,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n", n, v.GetChTime(), line->GetSprocketTorque(LEFT),
                 line->GetSprocketTorque(RIGHT), line->GetOutputDriveshaftSpeed(), v.GetPowertrainAssembly()->GetOutputTorque(),
                 v.GetEngine()->GetMotorSpeed(), v.GetTransmission()->GetCurrentGear());
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    int steps = std::stoi(argv[1]), move = std::stoi(argv[5]), move_at = std::stoi(argv[7]);
    std::string out = argv[2];
    SetChronoDataPath(std::string(argv[3]) + "/");
    SetVehicleDataPath(std::string(argv[4]) + "/");
    cosim::InitializeFramework(0);
    const double step = 5e-4;
    ChVehicleCosimBaseNode* node = nullptr;
    ChVehicleCosimTrackedVehicleNode* car = nullptr;
    if (rank == MBS_NODE_RANK) {
        csv = std::fopen((out + ".csv").c_str(), "w");
#ifdef CH_TRACKED_JSON
        car = new ChVehicleCosimTrackedVehicleNode(GetVehicleDataFile(argv[8]), GetVehicleDataFile(argv[9]),
                                                  GetVehicleDataFile(argv[10]));
#else
        car = new ChVehicleCosimTrackedVehicleNode(
            chrono_types::make_shared<m113::M113_Vehicle_SinglePin>(false, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, false, false, nullptr),
            chrono_types::make_shared<ChPowertrainAssembly>(
                         chrono_types::make_shared<m113::M113_EngineShafts>("Engine"),
                         chrono_types::make_shared<m113::M113_AutomaticTransmissionShafts>("Transmission")));
#endif
        car->SetInitialLocation(ChVector3d(5, 0, std::stod(argv[6])));
        car->SetInitialYaw(0);
        node = car;
    } else {
        auto terrain = new ChVehicleCosimTerrainNodeRigid(GetVehicleDataFile("cosim/terrain/rigid.json"), ChContactMethod::SMC);
        terrain->SetDimensions(20, 5);
        node = terrain;
    }
    std::shared_ptr<ChSolver> selected;
    if (car && argc == 12 && std::string(argv[11]) == "caller") {
        auto sys = car->GetVehicle()->GetSystem();
        sys->SetSolverType(ChSolver::Type::SPARSE_LU);
        selected = sys->GetSolver();
    }
#ifdef CH_BOX_CYLINDER_REFERENCE
    if (car)
        ConfigureFaceQuery(*car, argc == 10 && std::string(argv[9]) == "face");
#endif
    node->SetVerbose(false);
    node->SetStepSize(step);
    node->SetOutDir(out + "_dir", "");
    node->Initialize();
    auto contacts = chrono_types::make_shared<Contacts>();
    if (car) {
        auto sys = car->GetVehicle()->GetSystem();
        auto solver = sys->GetSolver();
        if (selected) {
            if (solver != selected)
                throw std::runtime_error("The vehicle replaced the caller's solver");
        } else if (car->GetVehicle()->HasBushings()) {
            if (solver->GetType() != ChSolver::Type::SPARSE_LU)
                throw std::runtime_error("Expected a direct solver for compliant pin joints");
        } else if (solver->GetType() != ChSolver::Type::BARZILAIBORWEIN || solver->AsIterative()->GetMaxIterations() != 100) {
            throw std::runtime_error("Unexpected rigid track solver or iteration budget");
        }
        for (auto& b : sys->GetBodies())
            contacts->ids.insert({b.get(), (int)contacts->ids.size()});
        shoes[0] = car->GetVehicle()->GetNumTrackShoes(LEFT);
        shoes[1] = car->GetVehicle()->GetNumTrackShoes(RIGHT);
#ifdef CH_WHEEL_INPUTS
        ReadLoads(argv[8]);
        contacts->normals = std::fopen((out + "-normals.csv").c_str(), "w");
        if (!contacts->normals || sys->GetContactContainer()->GetAddContactCallback())
            throw std::runtime_error("Cannot record solver inputs");
        sys->GetContactContainer()->RegisterAddContactCallback(contacts->inputs);
#endif
        state(*car->GetVehicle(), 0);
    }
#ifdef CH_TRACKED_JSON
    const int count = steps == 0 ? 1 : steps;
#else
    const int count = steps + 1;
#endif
    for (int is = 0; is < count; ++is) {
        // The label of the state before the step.
        int n = is == steps ? steps + 1 : is;
        if (car && is == steps) {
            auto sys = car->GetVehicle()->GetSystem();
            for (auto side : {LEFT, RIGHT}) {
                auto gear = car->GetVehicle()->GetTrackAssembly(side)->GetSprocket()->GetGearBody();
                gear->SetPos(gear->GetPos() + gear->GetRot().GetAxisY() * (side == LEFT ? 0.03 : -0.03));
#ifdef CH_TRACKED_JSON
                gear->SetPos(gear->GetPos() + ChVector3d(0.008, 0, 0));
#endif
                // A smooth system runs no Update before a step: the gears must move the markers of their joints.
                gear->Update(sys->GetChTime(), UpdateFlags::UPDATE_ALL_NO_VISUAL);
            }
            for (auto& link : sys->GetLinks())
                link->Update(sys->GetChTime(), UpdateFlags::UPDATE_ALL_NO_VISUAL);
            state(*car->GetVehicle(), n);
        }
        if (car)
            receiving = n;
#ifdef CH_BOX_CYLINDER_TEST
        if (car && is == 1) {
            // Keep the archived step-1 pose and manifold before changing either setting.
#ifdef CH_BOX_CYLINDER_SWEEP
            ConfigureFaceQuery(*car, move_at != 0);
#else
            EnableBoxCylinderFace(move_at != 0);
#endif
            if (move == 2) {
                auto wheel = car->GetVehicle()->GetSystem()->GetBodies().at(89);
                auto q = wheel->GetRot();
                double x = -2.451058868619425e-8;
                double z = 1.6242901458265034e-8;
#ifdef CH_BOX_CYLINDER_SWEEP
                if (argc > 8) {
                    const double scale = std::stod(argv[8]);
                    x = q.e1() + scale * (x - q.e1());
                    z = q.e3() + scale * (z - q.e3());
                }
#endif
                wheel->SetRot(ChQuaterniond(q.e0(), x, q.e2(), z));
            }
#ifdef CH_BOX_CYLINDER_SWEEP
            const auto& q = car->GetVehicle()->GetSystem()->GetBodies().at(89)->GetRot();
            std::fprintf(csv, "Q,1,89,%.17g,%.17g,%.17g,%.17g\n", q.e0(), q.e1(), q.e2(), q.e3());
#endif
        }
#else
        if (car && move && is == move_at) {
            unsigned int pattern = 1;
            for (auto& b : car->GetVehicle()->GetSystem()->GetBodies()) {
                ChVector3d p = b->GetPos();
                for (int k = 0; k < 3; k++) {
                    pattern = pattern * 1103515245u + 12345u;
                    double to = (pattern >> 16) % 2 ? 1e9 : -1e9;
                    for (int i = 0; i < move; i++)
                        p[k] = std::nextafter(p[k], to);
                }
                b->SetPos(p);
            }
        }
#endif
        node->Synchronize(is, is * step);
#ifdef CH_WHEEL_INPUTS
        contacts->inputs->contacts.clear();
        contacts->index = 0;
#endif
        node->Advance(step);
        if (car) {
#ifdef CH_BOX_CYLINDER_SWEEP
            if (n == 1)
                idler_points(*car->GetVehicle()->GetSystem());
#endif
            contacts->step = n;
            car->GetVehicle()->GetSystem()->GetContactContainer()->ReportAllContacts(contacts);
            state(*car->GetVehicle(), n + 1);
#ifdef CH_TRACKED_OUTPUT
            car->OutputData(is);
#endif
        }
    }
#ifdef CH_WHEEL_INPUTS
    if (car && std::fclose(contacts->normals))
        throw std::runtime_error("Cannot write solver inputs");
#endif
    if (csv)
        std::fclose(csv);
    delete node;
    MPI_Finalize();
    return 0;
}
CPP
mkdir "$tmp/vdata"
for e in "$root/data/vehicle"/*; do ln -s "$e" "$tmp/vdata/"; done
ln -s "$root/data/vehicle" "$tmp/vdata/vehicle"
flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
if [[ ${3:-} == --json || ${3:-} == --json-inertia || ${3:-} == --json-inertia-legacy || ${3:-} == --mixed || ${3:-} == --rollers || ${3:-} == --double-pin || ${3:-} == --double-pin-legacy || ${3:-} == --two-connectors ]]; then
    vehicle=M113/vehicle/M113_Vehicle_SinglePin.json
    power=M113/powertrain/M113_
    type=Shafts
    height=0.59
    steps=4
    name=json
    callback=()
    if [[ $3 == --json ]]; then
        callback=(-DCH_TRACKED_OUTPUT)
    elif [[ $3 == --json-inertia || $3 == --json-inertia-legacy ]]; then
        callback=(-DCH_TRACKED_INERTIA)
    fi
    if [[ $3 == --rollers ]]; then
        vehicle=Marder/vehicle/marder_sp_joints_shafts.json
        power=Marder/powertrain/Marder_
        type=SimpleMap
        height=1
        steps=1
        name=rollers
    elif [[ $3 == --double-pin || $3 == --double-pin-legacy || $3 == --two-connectors ]]; then
        vehicle=M113/vehicle/M113_Vehicle_DoublePin.json
        steps=0
        name=${3#--}
        if [[ $3 == --two-connectors ]]; then
            # Work on private copies. A two-connector shoe needs a bushing at every pin.
            unlink "$tmp/vdata/M113"
            cp -r "$root/data/vehicle/M113" "$tmp/vdata/"
            sed -i 's/"One Connector"/"Two Connectors"/' "$tmp/vdata/M113/track_shoe/M113_TrackShoeDoublePin.json"
            sed -i '/"Number Shoes"/a\      "Bushing Data": {"Stiffness Linear": 7e7, "Damping Linear": 3500, "Stiffness Rotational": 1e5, "Damping Rotational": 50},' \
                "$tmp/vdata/M113/track_assembly/M113_TrackAssemblyDoublePin_"{Left,Right}.json
        elif [[ $3 == --double-pin-legacy ]]; then
            source "$(dirname "$0")/legacy-double-pin.bash"
            legacy_double_pin "$root" "$tmp" --contacts
            callback=(-rdynamic -DCH_API_COMPILE_VEHICLE "$tmp/legacy-shoe.cpp" "$tmp/legacy-arc.cpp")
        fi
    fi
    mpicxx "${flags[@]}" -DCH_TRACKED_JSON "$tmp/tracked.cpp" "${callback[@]}" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/tracked"
    if [[ $3 == --mixed ]]; then
        for pair in Shafts-SimpleMap SimpleMap-Shafts Simple-Shafts; do
            case $pair in
                Shafts-SimpleMap) name=shaft-engine ;;
                SimpleMap-Shafts) name=map-engine ;;
                Simple-Shafts) name=simple-engine ;;
            esac
            (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" "$steps" "$tmp/$name" "$root/data" "$tmp/vdata" 0 "$height" 0 \
                "$vehicle" "${power}Engine${pair%-*}.json" "${power}AutomaticTransmission${pair#*-}.json" > "$tmp/$name.log")
            cp "$tmp/$name.csv" "$out/vehicle-cosim-tracked-$name.csv"
        done
        exit 0
    fi
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" "$steps" "$tmp/json" "$root/data" "$tmp/vdata" 0 "$height" 0 \
        "$vehicle" "${power}Engine${type}.json" "${power}AutomaticTransmission${type}.json" > "$tmp/json.log")
    if [[ $3 == --two-connectors ]]; then
        (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" "$steps" "$tmp/caller" "$root/data" "$tmp/vdata" 0 "$height" 0 \
            "$vehicle" "${power}Engine${type}.json" "${power}AutomaticTransmission${type}.json" caller > "$tmp/caller.log")
        cmp "$tmp/json.csv" "$tmp/caller.csv"
    fi
    if [[ $3 == --json-inertia || $3 == --json-inertia-legacy ]]; then
        # Reject the other build before replacing any fixture. This M113 has
        # three negative diagonal entries only with the legacy COM shift.
        sign=1
        if [[ $3 == --json-inertia-legacy ]]; then sign=-1; fi
        awk -F, -v sign="$sign" '$1 == "I" {
                if (NF != 19 || $2 != i+0 || $11*sign <= 0 || $15*sign <= 0 || $19*sign <= 0) exit 1
                print; ++i
            }
            END { if (i != 5) exit 1 }' "$tmp/json.csv" > "$tmp/inertia.csv"
        cp "$tmp/inertia.csv" "$out/vehicle-cosim-tracked-${3#--json-}.csv"
        exit 0
    fi
    if [[ $3 == --json ]]; then
        # Keep the original numeric tokens and exclude only the four wall-clock timers.
        awk 'NR == FNR {
                 if (NF != 8) exit 1
                 row[NR] = "R," $1 "," $2 "," $3 "," $4
                 next
             }
             NF != 1 || FNR != 1 { exit 1 }
             { print row[++i] "," $1 }
             END { if (NR != 8 || i != 4) exit 1 }' \
            "$tmp/json_dir/MBS/results.dat" "$tmp/json_dir/MBS"/simulation/data_*.dat \
            > "$out/vehicle-cosim-tracked-output.csv"
    fi
    cp "$tmp/json.csv" "$out/vehicle-cosim-tracked-$name.csv"
    exit 0
fi
# The sources of the vehicle are compiled here, four at a time.
flags+=(-DCH_API_COMPILE_MODELS)
find "$root/src/chrono_models/vehicle/m113" -name '*.cpp' ! -name 'M113.cpp' > "$tmp/list"
# OBJ (a folder) keeps the objects for the next run.
obj=${OBJ:-$tmp/obj}
if [ ! -d "$obj" ]; then
    mkdir "$obj"
    xargs -a "$tmp/list" -P 4 -I{} sh -c 'o=$1; f=$2; shift 2; exec mpicxx "$@" -c "$f" -o "$o/$(basename "$f").o"' _ "$obj" {} "${flags[@]}"
fi
if [[ ${3:-} == --wheel-inputs || ${3:-} == --box-cylinder-reference ]]; then
    if [[ $3 == --box-cylinder-reference ]]; then flags+=(-DCH_BOX_CYLINDER_REFERENCE); fi
    table="$root/rust/tests/vehicle-cosim-tracked-steps.csv"
    mpicxx "${flags[@]}" -DCH_WHEEL_INPUTS "$tmp/tracked.cpp" "$obj"/*.o \
        -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/tracked"
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" 36 "$tmp/inputs" \
        "$root/data" "$tmp/vdata" 0 0.59 0 "$table" > "$tmp/inputs.log")
    cmp "$table" "$tmp/inputs.csv"
    if [[ $3 == --box-cylinder-reference ]]; then
        cmp "$root/rust/tests/vehicle-cosim-tracked-wheel-inputs.csv" "$tmp/inputs-normals.csv"
        (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" 36 "$tmp/face" \
            "$root/data" "$tmp/vdata" 0 0.59 0 "$table" face > "$tmp/face.log")
        if cmp -s "$table" "$tmp/face.csv"; then
            echo "Face query did not change the stock trajectory" >&2
            exit 1
        fi
        cp "$tmp/face.csv" "$out/vehicle-cosim-tracked-face.csv"
        cp "$tmp/face-normals.csv" "$out/vehicle-cosim-tracked-face-inputs.csv"
    else
        cp "$tmp/inputs-normals.csv" "$out/vehicle-cosim-tracked-wheel-inputs.csv"
    fi
    exit 0
fi
if [[ ${3:-} == --box-cylinder || ${3:-} == --box-cylinder-sweep ]]; then
    here=$(dirname "$(realpath "$0")")
    if [[ $3 == --box-cylinder-sweep ]]; then
        query_args=(-DCH_BOX_CYLINDER_SWEEP)
    else
        query_args=(-rdynamic "$here/box-cylinder-query.cpp")
    fi
    mpicxx "${flags[@]}" -DCH_BOX_CYLINDER_TEST "$tmp/tracked.cpp" "${query_args[@]}" \
        "$obj"/*.o -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/probe"
    for query in legacy face; do
        on=0
        if [[ $query == face ]]; then on=1; fi
        for move in 0 2; do
            name=$query-rotate$move
            (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/probe" 4 "$tmp/$name" \
                "$root/data" "$tmp/vdata" "$move" 0.59 "$on" > "$tmp/$name.log")
            cp "$tmp/$name.csv" "$out/$name.csv"
        done
    done
    # Detect an inactive face query. On the original #621 build the
    # two legacy depths differed by 0.412 mm and the force vectors by 238.88 N.
    # The face diagnostic gave identical depths and 26 contacts at label 2.
    awk -F, '
        $1=="B" && $2==1 {
            if (($3 in body) && body[$3]!=$0) { print "Different initial body state", $3; exit 1 }
            body[$3]=$0
        }
        $1=="C" && $2==1 && $3==89 && $4==123 && $6 < -1.1 {
            print FILENAME, "point A", $5,$6,$7, "distance", $14, "force", $15,$16,$17
            if (++hits[FILENAME] != 1) exit 1
            if (FILENAME ~ /face-rotate0.csv$/) {
                d=$14; fx=$15; fy=$16; fz=$17
            }
            if (FILENAME ~ /face-rotate2.csv$/) {
                error=sqrt(($15-fx)^2+($16-fy)^2+($17-fz)^2)
                if (($14-d)^2 > 1e-14 || error > 1e-5) {
                    print "Face replay diverged. Check that the selected face query is active."
                    exit 1
                }
            }
        }
        $1=="C" && $2==2 { count[FILENAME]++ }
        END {
            for (i=1; i<ARGC; i++) {
                print ARGV[i], "contacts at label 2", count[ARGV[i]]
                if (hits[ARGV[i]] != 1 || !count[ARGV[i]]) exit 1
            }
            if (count[ARGV[3]] != count[ARGV[4]]) exit 1
        }' "$out"/{legacy,face}-rotate{0,2}.csv
    if [[ $3 == --box-cylinder-sweep ]]; then
        scales=(-1 -0.1 0.1 -0.01 0.01 -0.001 0.001)
        for scale in "${scales[@]}"; do
            name=face-scale$scale
            (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/probe" 4 "$tmp/$name" \
                "$root/data" "$tmp/vdata" 2 0.59 1 "$scale" > "$tmp/$name.log")
            cp "$tmp/$name.csv" "$out/$name.csv"
        done
        python3 "$here/box-cylinder-wrench.py" "$out" "${scales[@]}"
    fi
    exit 0
fi
if [[ -n ${MATCH_ARCHIVE:-} ]]; then
    # Compare fresh runs with identical model objects, link order and exported
    # inline definitions. The 100-iteration solve amplifies rounding differences.
    old=$(realpath "$MATCH_ARCHIVE")
    sed -n '/^cat >.*tracked.cpp/,/^CPP$/p' "$old/src/tests/rust/vehicle-cosim-tracked-steps.sh" | sed '1d;$d' > "$tmp/old.cpp"
    build_driver() {
        local name=$1 source=$2
        mpicxx -I"$source/src" "${flags[@]}" -c "$tmp/$name.cpp" -o "$tmp/$name.o"
        mpicxx -I"$source/src" "${flags[@]}" -O0 -UCH_API_COMPILE_MODELS -DCH_API_COMPILE_VEHICLE -rdynamic \
            "$tmp/$name.o" "$source/src/chrono_vehicle/ChVehicle.cpp" "$source"/src/chrono_vehicle/cosim/ChVehicleCosim{TerrainNode,TrackedMBSNode}.cpp \
            "$source/src/chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.cpp" "$obj"/*.o \
            -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/$name"
    }
    build_driver tracked "$root"
    build_driver old "$old"
else
    mpicxx "${flags[@]}" "$tmp/tracked.cpp" "$obj"/*.o -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/tracked"
fi
run_driver() {
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/$1" "${STEPS:-36}" "$tmp/$1-output" "$root/data" "$tmp/vdata" "${MOVE:-0}" "${Z:-0.59}" "${MOVE_AT:-0}" > "$tmp/$1.log")
    cp "$tmp/$1-output.csv" "$out/$2.csv"
}
run_driver tracked vehicle-cosim-tracked-steps
if [[ -n ${MATCH_ARCHIVE:-} ]]; then
    run_driver old before
fi
