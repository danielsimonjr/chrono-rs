#!/usr/bin/env bash
# Usage: bash precice-adapter.sh BUILD OUT
# The real ChPreciceAdapter.cpp compiled against an in-memory
# precice::Participant that replays a scripted coupling partner, with a probe
# participant that records every callback. Inputs: rust/tests/precice/*.
# Each CSV row is case, event code, then numbers (see rust/tests/precice_adapter.rs).
# Partner script: windows of `window` seconds until `end`; `iterations` passes
# per window (more than one asks for checkpoints); the maximum step is the
# rest of the window; read values are 1000 w + 100 k + 10 id + c + 0.5 t
# + 0.01 mesh + 0.001 data for window w, pass k, vertex id, component c,
# time t within the window plus the relative read time.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-adapter.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cat > "$tmp/precice/precice.hpp" <<'CPP'
#pragma once
#include <cmath>
#include <map>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>
namespace mock {
struct Script {
    double window = 0.1, end = 0.3;
    int iterations = 1;
    bool initial_data = false;
    int id = 0;
    std::ostream* csv = nullptr;
};
inline Script script;
inline int code(const std::string& s) {
    static const std::map<std::string, int> codes = {
        {"SolidMesh", 1}, {"SolidPlane", 2}, {"SolidAddedMass1", 3}, {"SolidAddedMass2", 4}, {"FluidAddedMass", 5},
        {"FluidMesh", 6}, {"Force", 1}, {"Displacement", 2}, {"Pressure", 3}, {"Flux", 4}, {"am1", 5}, {"am2", 6}};
    return codes.at(s);
}
inline void row(int event, const std::vector<double>& values) {
    *script.csv << script.id << ',' << event;
    for (double v : values)
        *script.csv << ',' << v;
    *script.csv << '\n';
}
}  // namespace mock
namespace precice {
class Participant {
  public:
    Participant(std::string_view, std::string_view, int, int) : m_write(mock::script.iterations > 1) {}
    int getMeshDimensions(std::string_view mesh) const {
        std::string m(mesh);
        return m == "SolidPlane" ? 2 : 3;
    }
    int getDataDimensions(std::string_view, std::string_view data) const {
        std::string d(data);
        return (d == "Force" || d == "Displacement") ? 3 : 1;
    }
    void setMeshVertices(std::string_view mesh, const std::vector<double>& positions, std::vector<int>& ids) {
        std::string m(mesh);
        int dim = getMeshDimensions(mesh);
        std::vector<double> values = {double(mock::code(m)), double(positions.size() / dim)};
        for (size_t i = 0; i < ids.size(); i++)
            ids[i] = m_next[m]++;
        values.insert(values.end(), positions.begin(), positions.end());
        mock::row(15, values);
    }
    bool requiresInitialData() { return mock::script.initial_data; }
    void initialize() { mock::row(11, {}); }
    double getMaxTimeStepSize() const { return mock::script.window - m_offset; }
    bool isCouplingOngoing() const { return m_ongoing; }
    bool isTimeWindowComplete() const { return m_complete; }
    bool requiresWritingCheckpoint() {
        bool r = m_write;
        m_write = false;
        return r;
    }
    bool requiresReadingCheckpoint() {
        bool r = m_read;
        m_read = false;
        return r;
    }
    void advance(double dt) {
        mock::row(12, {dt});
        const auto& s = mock::script;
        m_offset += dt;
        m_complete = false;
        if (m_offset >= s.window - 1e-12) {
            m_offset = 0;
            if (m_pass + 1 < s.iterations) {
                m_pass++;
                m_read = true;
            } else {
                m_pass = 0;
                m_window++;
                m_complete = true;
                m_write = s.iterations > 1;
                m_ongoing = m_window * s.window < s.end - 1e-12;
            }
        }
    }
    void writeData(std::string_view mesh, std::string_view data, const std::vector<int>& ids,
                   const std::vector<double>& values) {
        std::vector<double> v = {double(mock::code(std::string(mesh))), double(mock::code(std::string(data))),
                                 double(ids.size())};
        v.insert(v.end(), values.begin(), values.end());
        mock::row(14, v);
    }
    void readData(std::string_view mesh, std::string_view data, const std::vector<int>& ids, double rel,
                  std::vector<double>& values) {
        int m = mock::code(std::string(mesh)), d = mock::code(std::string(data));
        size_t dim = values.size() / std::max<size_t>(ids.size(), 1);
        for (size_t i = 0; i < ids.size(); i++)
            for (size_t c = 0; c < dim; c++)
                values[i * dim + c] = 1000.0 * m_window + 100.0 * m_pass + 10.0 * ids[i] + c +
                                      0.5 * (m_offset + rel) + 0.01 * m + 0.001 * d;
        std::vector<double> v = {double(m), double(d), rel};
        v.insert(v.end(), values.begin(), values.end());
        mock::row(13, v);
    }
    void finalize() { mock::row(16, {}); }
    bool requiresMeshConnectivityFor(std::string_view) const { return false; }
    void setMeshEdges(std::string_view, const std::vector<int>&) {}

  private:
    double m_offset = 0;
    int m_window = 0, m_pass = 0;
    bool m_write, m_read = false, m_complete = false, m_ongoing = true;
    std::map<std::string, int> m_next;
};
}  // namespace precice
CPP
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_precice/ChPreciceAdapter.h"
#include "chrono/functions/ChFunctionRamp.h"
#include <fstream>
#include <iomanip>
#include <numeric>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

struct Options {
    std::string participant = "Solid";
    bool yaml = false;
    bool interfaces = true;
    bool gravity = true;
    double step = 0.04;
    size_t bodies = 0;
    bool window_end = false;
    bool frame = false;
};

// Events: 1 initialize, 2 read data (state, sum of each read block), 3 write
// checkpoint (time, state), 4 read checkpoint (time, state), 5 advance (time,
// step, new state), 6 solver gravity query, 7 solver gravity set (x, y, z),
// 8 finalize (state), 9 added mass received (sum of i+1 weighted entries per
// block), 30 interface report after initialization.
class Probe : public ChPreciceAdapter {
  public:
    Probe(const std::string& xml, const std::string& dir, const Options& o) : ChPreciceAdapter(xml), m_o(o) {
        if (o.yaml) {
            ReadParticipantConfigurationYAML(dir + "/solid.yaml");
            return;
        }
        SetParticipantName(o.participant);
        if (o.window_end)
            SetCouplingReadTime(CouplingReadTime::WINDOW_END);
        if (!o.interfaces)
            return;
        if (o.participant == "Fluid") {
            AddCouplingMeshInterface("FluidMesh", CouplingMeshType::GENERIC, {"Force"}, {"Displacement"});
        } else {
            AddCouplingMeshInterface("SolidMesh", CouplingMeshType::RIGID_BODY_POINTS, {"Displacement"}, {"Force"});
            AddCouplingMeshInterface("SolidPlane", CouplingMeshType::FEA_MESH_NODES, {"Flux"}, {"Pressure"});
        }
    }
    void Report() {
        for (const auto& mesh : GetCouplingMeshNames()) {
            std::vector<double> v = {double(mock::code(mesh)), double(GetCouplingMeshDimensions(mesh)),
                                     double(GetNumVertices(mesh)), double(int(GetCouplingMeshType(mesh)))};
            for (auto list : {GetWriteDataNamesOnMesh(mesh), GetReadDataNamesOnMesh(mesh)})
                for (const auto& d : list) {
                    v.push_back(mock::code(d));
                    v.push_back(GetCouplingDataDimensions(mesh, d));
                    v.push_back(GetCouplingDataUsed(mesh, d));
                    if (m_o.yaml)
                        v.push_back(int(GetCouplingDataType(mesh, d)));
                }
            row(30, v);
        }
        row(31, {double(int(GetCouplingReadTime())), GetMaxTimeStepSize()});
    }
    using ChPreciceAdapter::GetCouplingDataTypeAsString;
    using ChPreciceAdapter::ReadPoints;
    using ChPreciceAdapter::SetVerticesToData;
    void Frame() { SetFrameAcceleration(ChVector3d(0, 2, 0), chrono_types::make_shared<ChFunctionRamp>(0.5, 3.0)); }

  private:
    void InitializeParticipant() override {
        row(1, {});
        if (m_o.participant == "Fluid") {
            RegisterMesh("FluidMesh", std::vector<ChVector3d>{{0, 0, 0}, {0, 1, 0}});
            return;
        }
        RegisterMesh("SolidMesh", std::vector<ChVector3d>{{0, 0, 0}, {1, 0, 0}, {0, 2, 0.5}});
        if (m_coupling_meshes.count("SolidPlane"))
            RegisterMesh("SolidPlane", std::vector<double>{0, 0, 0.5, 0.25});
    }
    void OnReadData() override {
        std::vector<double> v = {m_x};
        for (auto& [mesh, info] : m_coupling_meshes)
            for (const auto& d : m_data_read[mesh])
                if (info.data[d].used) {
                    const auto& x = GetDataBlock(mesh, d);
                    double sum = std::accumulate(x.begin(), x.end(), 0.0);
                    v.push_back(sum);
                    m_force += sum;
                }
        row(2, v);
    }
    void OnWriteData() override {
        if (m_o.participant == "Fluid") {
            SetDataBlock("FluidMesh", "Force", {m_x, 1, 2, m_x, -1, 0.5});
            return;
        }
        std::vector<double> d;
        for (int i = 0; i < 3; i++)
            for (int c = 0; c < 3; c++)
                d.push_back(m_x + i + 0.1 * c);
        SetDataBlock("SolidMesh", "Displacement", d);
        // SetDataBlock on an undeclared name writes through end() in C++.
        if (m_coupling_meshes.count("SolidPlane") && m_coupling_meshes["SolidPlane"].data.count("Flux"))
            SetDataBlock("SolidPlane", "Flux", {m_x, 2 * m_x});
    }
    void OnReadCheckpoint(double t) override {
        row(4, {t, m_x});
        m_x = m_saved;
    }
    void OnWriteCheckpoint(double t) override {
        row(3, {t, m_x});
        m_saved = m_x;
    }
    double GetSolverTimeStep(double max) const override { return std::min(max, m_o.step); }
    void AdvanceParticipant(double t, double dt) override {
        m_x += dt * (1 + 1e-4 * m_force + 0.01 * m_g.y());
        m_force = 0;
        row(5, {t, dt, m_x});
    }
    void FinalizeParticipant() override { row(8, {m_x}); }
    ChVector3d GetSolverGravity() const override {
        if (!m_o.gravity)
            return ChPreciceAdapter::GetSolverGravity();
        row(6, {});
        return {0, -9.81, 0};
    }
    void SetSolverGravity(const ChVector3d& g) override {
        if (!m_o.gravity)
            ChPreciceAdapter::SetSolverGravity(g);
        m_g = g;
        row(7, {g.x(), g.y(), g.z()});
    }
    size_t GetNumFsiBodies() const override { return m_o.bodies ? m_o.bodies : ChPreciceAdapter::GetNumFsiBodies(); }
    void OnReadDataAM(const std::vector<ChMatrix66d>& blocks) override {
        std::vector<double> v;
        for (const auto& b : blocks) {
            double s = 0;
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++)
                    s += (6 * r + c + 1) * b(r, c);
            v.push_back(s);
        }
        row(9, v);
    }
    void OnWriteDataAM(std::vector<ChMatrix66d>& blocks) override {
        for (size_t b = 0; b < blocks.size(); b++)
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++)
                    blocks[b](r, c) = b + 0.1 * r + 0.01 * c + m_x;
    }
    void OnWriteOutput(int, double) override {}

    Options m_o;
    double m_x = 0.25, m_saved = 0, m_force = 0;
    ChVector3d m_g = {0, -9.81, 0};
};

static void run(int id, const std::string& dir, const std::string& xml, const Options& o, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        Probe probe(dir + "/" + xml, dir, o);
        if (o.frame)
            probe.Frame();
        probe.InitializeSimulation();
        probe.Report();
        probe.RunSimulation();
        probe.FinalizeSimulation();
    } catch (const std::exception&) {
        row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    std::string dir = argv[2];
    Options solid;
    run(0, dir, "serial.xml", solid, {0.1, 0.3, 1, true});
    Options yaml = solid;
    yaml.yaml = true;
    yaml.step = 0.05;
    yaml.frame = true;
    run(1, dir, "implicit.xml", yaml, {0.1, 0.2, 3, false});
    Options receive = solid;
    receive.interfaces = true;
    receive.bodies = 2;
    receive.step = 0.1;
    Options am = receive;
    run(2, dir, "added-mass.xml", am, {0.1, 0.2, 1, false});
    Options fluid = solid;
    fluid.participant = "Fluid";
    fluid.bodies = 1;
    fluid.step = 1;
    run(3, dir, "added-mass.xml", fluid, {0.1, 0.2, 1, true});
    Options first = fluid;
    first.window_end = true;
    run(4, dir, "serial.xml", first, {});
    Options multi = solid;
    multi.window_end = true;
    run(5, dir, "multi.xml", multi, {});
    Options ghost = solid;
    ghost.participant = "Ghost";
    run(6, dir, "serial.xml", ghost, {});
    Options bare = solid;
    bare.interfaces = false;
    run(7, dir, "serial.xml", bare, {});
    Options both = solid;
    both.participant = "Both";
    both.interfaces = false;
    run(8, dir, "added-mass.xml", both, {});
    Options twice = both;
    twice.participant = "Twice";
    run(9, dir, "added-mass.xml", twice, {});
    Options still = solid;
    still.gravity = false;
    still.frame = true;
    run(10, dir, "serial.xml", still, {});
    run(11, dir, "missing.xml", solid, {});
    run(12, dir, "solid.yaml", solid, {});
    // Utilities: flattened vertices and the point reader.
    mock::script.id = 13;
    row(20, Probe::SetVerticesToData(std::vector<ChVector2d>{{1, 2}, {-3, 4.5}}));
    row(20, Probe::SetVerticesToData(std::vector<ChVector3d>{{1, 2, 3}, {-4, 5, 6.5}}));
    for (const char* file : {"points.txt", "points-unterminated.txt", "absent.txt"}) {
        try {
            std::vector<double> v;
            for (const auto& p : Probe::ReadPoints(dir + "/" + file)) {
                v.push_back(p.x());
                v.push_back(p.y());
                v.push_back(p.z());
            }
            row(21, v);
        } catch (const std::exception&) {
            row(99, {});
        }
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE \
    -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp -o "$tmp/reference"
"$tmp/reference" "$out/precice-adapter.csv" "$root/rust/tests/precice"
