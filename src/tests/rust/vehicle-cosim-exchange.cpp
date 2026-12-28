// Two MPI ranks exercise the production MBS and terrain protocols without any model assets.
// A single free chassis supplies deterministic poses for 63 left and 64 right shoe records.
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "chrono_vehicle/cosim/ChVehicleCosimTerrainNode.h"
#include "chrono_vehicle/cosim/ChVehicleCosimTrackedMBSNode.h"
#include "chrono_vehicle/cosim/ChVehicleCosimWheeledMBSNode.h"

using namespace chrono;
using namespace chrono::vehicle;

constexpr size_t max_count = std::numeric_limits<int>::max() / 13;
static_assert(cosim::detail::ObjectCount(max_count) == max_count);
static_assert(cosim::detail::ObjectCount(max_count + 1) == 0);
static_assert(cosim::detail::ObjectCount(std::numeric_limits<size_t>::max()) == 0);
static_assert(cosim::detail::ObjectCount(0) == 0);

static void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << std::endl;
        MPI_Abort(MPI_COMM_WORLD, 2);
        std::terminate();
    }
}

class Rig : public ChVehicleCosimDBPRigImposedSlip {
  public:
    Rig() : ChVehicleCosimDBPRigImposedSlip(ActuationType::SET_ANG_VEL, 2, 0.25) {}
    void Advance(double dt) override {
        steps.push_back(dt);
        ChVehicleCosimDBPRig::Advance(dt);
    }

    std::vector<double> steps;
};

template <typename Base>
class Chassis : public Base {
  public:
    Chassis() {
        this->SetVerbose(false);
        this->SetStepSize(1e-3);
        this->m_system->AddBody(body);
    }

    void InitializeMBS(const ChVector2d&, double) override {}
    void OnInitializeDBPRig(std::shared_ptr<ChFunction>) override {}
    std::shared_ptr<ChBody> GetChassisBody() const override { return body; }
    void PreAdvance(double dt) override { before.push_back(dt); }
    void PostAdvance(double dt) override { after.push_back(dt); }

    std::shared_ptr<ChBody> body = chrono_types::make_shared<ChBody>();
    std::vector<double> before;
    std::vector<double> after;
};

class Tracked : public Chassis<ChVehicleCosimTrackedMBSNode> {
  public:
    unsigned int GetNumTracks() const override { return 2; }
    size_t GetNumTrackShoes(int track) const override { return track ? 64 : 63; }
    size_t GetNumTrackShoes() const override { return 127; }
    std::shared_ptr<ChBody> GetTrackShoeBody(int, int) const override { return body; }
    utils::ChBodyGeometry GetTrackShoeContactGeometry() const override { return {}; }
    double GetTrackShoeMass() const override { return 1; }
    double GetSprocketAddendumRadius() const override { return 0.5; }
    BodyState GetTrackShoeState(int track, int shoe) const override {
        BodyState state{};
        state.pos = ChVector3d(63 * track + shoe, track, 0);
        state.rot = QUNIT;
        return state;
    }
    void ApplyTrackShoeForce(int track, int shoe, const TerrainForce& force) override {
        check(force.force.x() == 63 * track + shoe && force.moment.z() == -1, "corrupt shoe force");
        ++forces;
    }
    int forces = 0;
};

class OversizedTracked : public Tracked {
  public:
    size_t GetNumTrackShoes() const override { return max_count + 1; }
};

class Wheeled : public Chassis<ChVehicleCosimWheeledMBSNode> {
  public:
    void ApplyTireInfo(const std::vector<ChVector3d>&) override {}
    void ApplySpindleForce(unsigned int, const TerrainForce&) override {}
    unsigned int GetNumSpindles() const override { return 1; }
    std::shared_ptr<ChBody> GetSpindleBody(unsigned int) const override { return body; }
    double GetSpindleLoad(unsigned int) const override { return 1; }
    BodyState GetSpindleState(unsigned int) const override { return {}; }
};

class Terrain : public ChVehicleCosimTerrainNode {
  public:
    Terrain() : ChVehicleCosimTerrainNode(20, 5) { SetVerbose(false); }
    bool SupportsMeshInterface() const override { return false; }
    double GetInitHeight() const override { return 0; }
    ChSystem* GetSystemPostprocess() const override { return nullptr; }
    void OnInitialize(unsigned int count) override {
        check(count == 127 && m_init_loc.size() == count, "wrong shoe count");
        for (unsigned int i = 0; i < count; ++i)
            check(m_init_loc[i].x() == i && m_init_loc[i].y() == (i >= 63), "corrupt shoe location");
    }
    void OnAdvance(double) override {}
    void UpdateRigidProxy(unsigned int i, BodyState& state) override {
        check(state.pos.x() == i && state.pos.y() == (i >= 63) && state.rot.e0() == 1, "corrupt shoe state");
        ++states;
    }
    void GetForceRigidProxy(unsigned int i, TerrainForce& contact) override {
        contact.force = ChVector3d(i, 0, 0);
        contact.moment = ChVector3d(0, 0, -1);
    }
    int states = 0;
};

template <class Node>
static void substeps(bool attach) {
    Node node;
    auto rig = chrono_types::make_shared<Rig>();
    if (attach) {
        static_cast<ChVehicleCosimDBPRig&>(*rig).Initialize(node.body, 0.5, 1e-3);
        node.AttachDrawbarPullRig(rig);
    }
    for (const auto& expected : {std::vector<double>{0.001}, std::vector<double>{0.001, 0.001}, std::vector<double>{0.001, 0.001, 0.0005}}) {
        node.before.clear();
        node.after.clear();
        rig->steps.clear();
        const double start = node.body->GetSystem()->GetChTime();
        node.Advance(std::accumulate(expected.begin(), expected.end(), 0.));
        const double elapsed = node.body->GetSystem()->GetChTime() - start;
        check(node.before.size() == expected.size() && node.before == node.after, "wrong integration schedule");
        const auto& observed = attach ? rig->steps : node.before;
        check(observed == node.before, "rig and integration durations disagree");
        for (size_t i = 0; i < expected.size(); ++i)
            check(std::abs(observed[i] - expected[i]) < 1e-12, "wrong substep duration");
        check(std::abs(std::accumulate(observed.begin(), observed.end(), 0.) - elapsed) < 1e-12, "elapsed time mismatch");
    }
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank, size;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    MPI_Comm_size(MPI_COMM_WORLD, &size);
    check(size == 2, "two ranks required");
    check(cosim::InitializeFramework(0) == MPI_SUCCESS, "MPI framework initialization failed");
    if (rank == MBS_NODE_RANK) {
        if (argc == 2 && std::string(argv[1]) == "--overflow") {
            OversizedTracked invalid;
            invalid.Initialize();
            check(false, "oversized shoe count was accepted");
        }
        Tracked node;
        node.Initialize();
        node.Synchronize(1, 0);
        check(node.forces == 127, "missing shoe forces");
        for (bool attach : {false, true}) {
            substeps<Tracked>(attach);
            substeps<Wheeled>(attach);
        }
        std::cout << "127 shoes, 381 location doubles, 1651 state doubles, 762 force doubles and both substep schedules passed" << std::endl;
    } else {
        Terrain node;
        node.Initialize();
        node.Synchronize(1, 0);
        check(node.states == 127, "missing shoe states");
    }
    MPI_Finalize();
}
