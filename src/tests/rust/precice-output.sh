#!/usr/bin/env bash
# Usage: bash precice-output.sh BUILD OUT
# The real ChPreciceAdapter.cpp compiled against the in-memory precice::Participant
# of precice-mock.hpp: the terminal messages of SetVerbose(true), the output frames
# of EnableOutput and SetOutputSettings and the ASCII output database. The probe
# participant follows precice-adapter.sh; its AdvanceParticipant starts with
# Output(time) and Render(time), as every Chrono participant does, and its
# OnWriteOutput writes the channel "x" (units "m") with the probe state.
# Inputs: rust/tests/precice/*, named relative to the source root. All cases run in one process, in order, so the
# function-static frame counter of ChPreciceAdapter::Output carries from one
# adapter to the next (ChPreciceAdapter.cpp:988).
# Headerless OUT/precice-output.csv, numbers with 17 significant digits:
#   case,40,frame,time                      OnWriteOutput
#   case,41,output,visualize,has_db         after FinalizeSimulation: output and
#                                           visualization still on (1/0), whether the
#                                           database exists (the build has no VSG)
#   case,50,hex                             one terminal line, its bytes in hexadecimal
#   case,51,hex                             one line of the output file, the same way
#   case,99                                 an exception
# Cases: 0 serial.xml, Solid with a point mesh and an FEA mesh, ASCII FRAMES at 20 Hz;
# 1 implicit.xml from solid.yaml (three passes per window, checkpoints), ASCII SERIES at
# 50 Hz, so that it writes frames after the six of case 0 and repeats them in each pass; 2 added-mass.xml receiving added mass, format NONE with output enabled; 3
# added-mass.xml sending added mass (Fluid), visualization enabled without rendering;
# 4 an unknown participant; 5 as case 0 again (the frame counter goes on).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-output.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_precice/ChPreciceAdapter.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

static std::ofstream* csv_file = nullptr;
static void text_row(int code, const std::string& line) {
    std::ostringstream hex;
    for (unsigned char c : line)
        hex << std::hex << std::setw(2) << std::setfill('0') << int(c);
    *csv_file << mock::script.id << ',' << code << ',' << hex.str() << '\n';
}

struct Options {
    std::string participant = "Solid";
    bool yaml = false;
    double step = 0.04;
    size_t bodies = 0;
    ChOutput::Format format = ChOutput::Format::ASCII;
    ChOutput::Mode mode = ChOutput::Mode::FRAMES;
    double fps = 20;
    bool output = true;
    bool visualize = false;
};

class Probe : public ChPreciceAdapter {
  public:
    Probe(const std::string& xml, const std::string& dir, const std::string& out, const Options& o)
        : ChPreciceAdapter(xml, "", true), m_o(o) {
        if (o.yaml)
            ReadParticipantConfigurationYAML(dir + "/solid.yaml");
        else {
            SetParticipantName(o.participant);
            if (o.participant == "Fluid")
                AddCouplingMeshInterface("FluidMesh", CouplingMeshType::GENERIC, {"Force"}, {"Displacement"});
            else if (o.participant == "Solid") {
                AddCouplingMeshInterface("SolidMesh", CouplingMeshType::RIGID_BODY_POINTS, {"Displacement"}, {"Force"});
                AddCouplingMeshInterface("SolidPlane", CouplingMeshType::FEA_MESH_NODES, {"Flux"}, {"Pressure"});
            }
        }
        EnableOutput(o.output);
        SetOutputDir(out);
        SetOutputSettings(o.format, o.mode, o.fps);
        EnableVisualization(o.visualize);
    }
    std::string Status() const {
        std::ostringstream s;
        s << m_output << ',' << m_visualize << ',' << (m_output_db != nullptr);
        return s.str();
    }
    void Close() { m_output_db.reset(); }

  private:
    void InitializeParticipant() override {
        if (m_o.participant == "Fluid") {
            RegisterMesh("FluidMesh", std::vector<ChVector3d>{{0, 0, 0}, {0, 1, 0}});
            return;
        }
        RegisterMesh("SolidMesh", std::vector<ChVector3d>{{0, 0, 0}, {1, 0, 0}, {0, 2, 0.5}});
        if (m_coupling_meshes.count("SolidPlane"))
            RegisterMesh("SolidPlane", std::vector<double>{0, 0, 0.5, 0.25});
    }
    void OnReadData() override {
        for (auto& [mesh, info] : m_coupling_meshes)
            for (const auto& d : m_data_read[mesh])
                if (info.data[d].used) {
                    const auto& x = GetDataBlock(mesh, d);
                    m_force += std::accumulate(x.begin(), x.end(), 0.0);
                }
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
        if (m_coupling_meshes.count("SolidPlane") && m_coupling_meshes["SolidPlane"].data.count("Flux"))
            SetDataBlock("SolidPlane", "Flux", {m_x, 2 * m_x});
    }
    void OnReadCheckpoint(double) override { m_x = m_saved; }
    void OnWriteCheckpoint(double) override { m_saved = m_x; }
    double GetSolverTimeStep(double max) const override { return std::min(max, m_o.step); }
    void AdvanceParticipant(double t, double dt) override {
        Output(t);
        Render(t);
        m_x += dt * (1 + 1e-4 * m_force);
        m_force = 0;
    }
    void FinalizeParticipant() override {}
    size_t GetNumFsiBodies() const override { return m_o.bodies ? m_o.bodies : ChPreciceAdapter::GetNumFsiBodies(); }
    void OnReadDataAM(const std::vector<ChMatrix66d>&) override {}
    void OnWriteDataAM(std::vector<ChMatrix66d>& blocks) override {
        for (auto& b : blocks)
            b.setConstant(m_x);
    }
    void OnWriteOutput(int frame, double time) override {
        row(40, {double(frame), time});
        m_output_db->Write(frame, time, std::vector<const ChAssembly::Components*>{}, {{"x", "m", m_x}});
    }

    Options m_o;
    double m_x = 0.25, m_saved = 0, m_force = 0;
};

static void run(int id, const std::string& dir, const std::string& xml, const Options& o, mock::Script s, const std::string& tmp) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    std::string out = tmp + "/case" + std::to_string(id);
    std::filesystem::create_directories(out);
    std::ostringstream captured;
    auto* saved = std::cout.rdbuf(captured.rdbuf());
    try {
        Probe probe(dir + "/" + xml, dir, out, o);
        probe.InitializeSimulation();
        probe.RunSimulation();
        probe.FinalizeSimulation();
        std::cout.rdbuf(saved);
        *csv_file << id << ",41," << probe.Status() << '\n';
        probe.Close();
    } catch (const std::exception&) {
        std::cout.rdbuf(saved);
        row(99, {});
    }
    std::cout.rdbuf(saved);
    std::istringstream lines(captured.str());
    for (std::string line; std::getline(lines, line);)
        text_row(50, line);
    const char* mode = o.mode == ChOutput::Mode::FRAMES ? "FRAMES" : "SERIES";
    std::ifstream file(out + "/mbs_results." + mode + ".txt");
    for (std::string line; std::getline(file, line);)
        text_row(51, line);
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    csv_file = &csv;
    mock::script.csv = &csv;
    std::string dir = argv[2];
    std::string tmp = argv[3];
    Options solid;
    run(0, dir, "serial.xml", solid, {0.1, 0.3, 1, true}, tmp);
    Options yaml = solid;
    yaml.yaml = true;
    yaml.step = 0.05;
    yaml.mode = ChOutput::Mode::SERIES;
    yaml.fps = 50;
    run(1, dir, "implicit.xml", yaml, {0.1, 0.2, 3, false}, tmp);
    Options am = solid;
    am.bodies = 2;
    am.step = 0.1;
    am.format = ChOutput::Format::NONE;
    run(2, dir, "added-mass.xml", am, {0.1, 0.2, 1, false}, tmp);
    Options fluid = solid;
    fluid.participant = "Fluid";
    fluid.bodies = 1;
    fluid.step = 1;
    fluid.output = false;
    fluid.visualize = true;
    run(3, dir, "added-mass.xml", fluid, {0.1, 0.2, 1, true}, tmp);
    Options ghost = solid;
    ghost.participant = "Ghost";
    run(4, dir, "serial.xml", ghost, {}, tmp);
    run(5, dir, "serial.xml", solid, {0.1, 0.3, 1, true}, tmp);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE \
    -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_precice/ChPreciceAdapter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp -o "$tmp/reference"
mkdir -p "$tmp/out"
# Relative input paths, so that the messages naming the configuration file do not
# depend on the checkout location.
(cd "$root" && "$tmp/reference" "$out/precice-output.csv" rust/tests/precice "$tmp/out")
