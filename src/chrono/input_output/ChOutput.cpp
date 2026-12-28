// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Implementation of the base class for a Chrono output database.
//
// =============================================================================

#include <map>
#include <numeric>
#include <stdexcept>
#include <type_traits>

#include "chrono/input_output/ChOutput.h"
#include "chrono/utils/ChUtils.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChNodeFEAxyzD.h"
    #include "chrono/fea/ChNodeFEAxyzrot.h"
#endif

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {

ChOutput::ChOutput(Mode mode) : m_mode(mode), m_buf_allocated(false) {}

void ChOutput::Write(int frame, double time, const ChAssembly::Components& components) {
    Write(frame, time, {&components});
}

void ChOutput::Write(int frame, double time, const std::vector<const ChAssembly::Components*>& components) {
    Write(frame, time, components, {});
}

void ChOutput::Write(int frame, double time, const std::vector<const ChAssembly::Components*>& components, const std::vector<Channel>& channels) {
#ifdef CHRONO_FEA
    // Check ownership before opening a frame or appending any series data. A mesh may be selected in several sets.
    std::map<std::string, const fea::ChMesh*> owners;
#endif
    for (const auto* set : components) {
        if (!set)
            throw std::invalid_argument("Missing output component set");
#ifdef CHRONO_FEA
        for (const auto& selection : set->mesh_nodes) {
            if (!selection.mesh || selection.nodes.size() != selection.node_ids.size())
                throw std::invalid_argument("Invalid output mesh node selection");
            auto [owner, inserted] = owners.emplace(GetMeshOutputName(*selection.mesh), selection.mesh.get());
            if (!inserted && owner->second != selection.mesh.get())
                throw std::invalid_argument("Distinct meshes share output name " + owner->first);
        }
#endif
    }

    switch (m_mode) {
        case Mode::FRAMES: {
            WriteTimeStamp(frame, time);

            // One call per kind so a frame writer can create one dataset with the exact final extent.
            auto write = [&](auto member, auto method) {
                if (components.size() == 1) {
                    (this->*method)(components.front()->*member);
                    return;
                }
                std::decay_t<decltype(components.front()->*member)> all;
                size_t count = 0;
                for (const auto* set : components)
                    count += (set->*member).size();
                all.reserve(count);
                for (const auto* set : components) {
                    const auto& items = set->*member;
                    all.insert(all.end(), items.begin(), items.end());
                }
                (this->*method)(all);
            };
            write(&ChAssembly::Components::bodies, &ChOutput::WriteBodies);
            write(&ChAssembly::Components::shafts, &ChOutput::WriteShafts);
            write(&ChAssembly::Components::joints, &ChOutput::WriteJoints);
            write(&ChAssembly::Components::couples, &ChOutput::WriteCouples);
            write(&ChAssembly::Components::bushings, &ChOutput::WriteBodyBodyLoads);
            write(&ChAssembly::Components::tsdas, &ChOutput::WriteLinSprings);
            write(&ChAssembly::Components::rsdas, &ChOutput::WriteRotSprings);
            write(&ChAssembly::Components::lin_motors, &ChOutput::WriteLinMotors);
            write(&ChAssembly::Components::rot_motors, &ChOutput::WriteRotMotors);
#ifdef CHRONO_FEA
            write(&ChAssembly::Components::mesh_nodes, &ChOutput::WriteMeshNodes);
#endif
            if (!channels.empty())
                WriteChannels(channels);

            break;
        }

        case Mode::SERIES: {
            // Compare the flattened sequence for each kind before appending any time or channel value.
            auto check = [&](auto member, const auto& buffers) {
                size_t n = 0;
                for (const auto* set : components) {
                    for (const auto& item : set->*member) {
                        if (!item || (m_buf_allocated && (n >= buffers.size() || buffers[n].id != item->GetIdentifier() || buffers[n].name != item->GetName())))
                            throw std::invalid_argument("Output SERIES component identity or order changed");
                        ++n;
                    }
                }
                if (m_buf_allocated && n != buffers.size())
                    throw std::invalid_argument("Output SERIES component count changed");
                return n;
            };
            auto n_bodies = check(&ChAssembly::Components::bodies, m_body_buf);
            auto n_shafts = check(&ChAssembly::Components::shafts, m_shaft_buf);
            auto n_joints = check(&ChAssembly::Components::joints, m_joint_buf);
            auto n_tsdas = check(&ChAssembly::Components::tsdas, m_tsda_buf);
            auto n_rsdas = check(&ChAssembly::Components::rsdas, m_rsda_buf);

#ifdef CHRONO_FEA
            std::vector<MeshNodeState> node_states;
            std::vector<MeshNodeBuffers> initial_nodes;
            for (const auto* set : components) {
                for (const auto& mn : set->mesh_nodes) {
                    auto mesh = GetMeshOutputName(*mn.mesh);
                    for (size_t i = 0; i < mn.nodes.size(); ++i) {
                        auto state = GetMeshNodeState(mn.nodes[i]);
                        if (!state.supported)
                            continue;
                        if (m_buf_allocated) {
                            if (node_states.size() >= m_node_buf.size())
                                throw std::invalid_argument("Output SERIES node count changed");
                            const auto& buf = m_node_buf[node_states.size()];
                            if (buf.mesh_id != mn.mesh->GetIdentifier() || buf.mesh != mesh || buf.id != mn.node_ids[i] ||
                                buf.has_rot != state.has_rot || buf.has_slope != state.has_slope)
                                throw std::invalid_argument("Output SERIES node identity or coordinates changed");
                        } else {
                            MeshNodeBuffers buf;
                            buf.mesh = mesh;
                            buf.mesh_id = mn.mesh->GetIdentifier();
                            buf.id = mn.node_ids[i];
                            buf.has_rot = state.has_rot;
                            buf.has_slope = state.has_slope;
                            initial_nodes.push_back(std::move(buf));
                        }
                        node_states.push_back(state);
                    }
                }
            }
            if (m_buf_allocated && node_states.size() != m_node_buf.size())
                throw std::invalid_argument("Output SERIES node count changed");
#endif

            if (m_buf_allocated) {
                if (channels.size() != m_channel_buf.size())
                    throw std::invalid_argument("Output SERIES channel count changed");
                for (size_t i = 0; i < channels.size(); ++i) {
                    if (channels[i].name != m_channel_buf[i].name || channels[i].units != m_channel_buf[i].units)
                        throw std::invalid_argument("Output SERIES channel name or units changed");
                }
            } else {
                m_body_buf.resize(n_bodies);
                m_shaft_buf.resize(n_shafts);
                m_joint_buf.resize(n_joints);
                m_tsda_buf.resize(n_tsdas);
                m_rsda_buf.resize(n_rsdas);
#ifdef CHRONO_FEA
                m_node_buf = std::move(initial_nodes);
#endif
                for (const auto& channel : channels)
                    m_channel_buf.push_back({channel.name, channel.units, {}});
                m_buf_allocated = true;
            }

            for (size_t i = 0; i < channels.size(); i++)
                m_channel_buf[i].values.push_back(channels[i].value);

            m_time.push_back(time);

            size_t i_body = 0;
            size_t i_shaft = 0;
            size_t i_joint = 0;
            size_t i_tsda = 0;
            size_t i_rsda = 0;
            for (auto c : components) {
                for (const auto& body : c->bodies) {
                    const auto& ref_frame = body->GetFrameRefToAbs();
                    const auto& p = ref_frame.GetPos();
                    const auto r = ref_frame.GetRot().GetCardanAnglesXYZ();
                    const auto& v = ref_frame.GetPosDt();
                    const auto w = ref_frame.GetAngVelParent();
                    auto& buf = m_body_buf[i_body++];
                    buf.id = body->GetIdentifier();
                    buf.name = body->GetName();
                    buf.pos.insert(buf.pos.end(), {p.x(), p.y(), p.z()});
                    buf.rot.insert(buf.rot.end(), {r.x(), r.y(), r.z()});
                    buf.lin_vel.insert(buf.lin_vel.end(), {v.x(), v.y(), v.z()});
                    buf.ang_vel.insert(buf.ang_vel.end(), {w.x(), w.y(), w.z()});
                }

                for (const auto& shaft : c->shafts) {
                    auto& buf = m_shaft_buf[i_shaft++];
                    buf.id = shaft->GetIdentifier();
                    buf.name = shaft->GetName();
                    buf.pos.push_back(shaft->GetPos());
                    buf.vel.push_back(shaft->GetPosDt());
                }

                for (const auto& joint : c->joints) {
                    const auto& f1 = joint->GetReaction1().force;
                    const auto& t1 = joint->GetReaction1().torque;
                    const auto& f2 = joint->GetReaction2().force;
                    const auto& t2 = joint->GetReaction2().torque;
                    auto& buf = m_joint_buf[i_joint++];
                    buf.id = joint->GetIdentifier();
                    buf.name = joint->GetName();
                    buf.force1.insert(buf.force1.end(), {f1.x(), f1.y(), f1.z()});
                    buf.torque1.insert(buf.torque1.end(), {t1.x(), t1.y(), t1.z()});
                    buf.force2.insert(buf.force2.end(), {f2.x(), f2.y(), f2.z()});
                    buf.torque2.insert(buf.torque2.end(), {t2.x(), t2.y(), t2.z()});
                }

                for (const auto& tsda : c->tsdas) {
                    const auto& p1 = tsda->GetPoint1Abs();
                    const auto& p2 = tsda->GetPoint2Abs();
                    auto& buf = m_tsda_buf[i_tsda++];
                    buf.id = tsda->GetIdentifier();
                    buf.name = tsda->GetName();
                    buf.point1.insert(buf.point1.end(), {p1.x(), p1.y(), p1.z()});
                    buf.point2.insert(buf.point2.end(), {p2.x(), p2.y(), p2.z()});
                    buf.len.push_back(tsda->GetLength());
                    buf.vel.push_back(tsda->GetVelocity());
                    buf.force.push_back(tsda->GetForce());
                }

                for (const auto& rsda : c->rsdas) {
                    auto& buf = m_rsda_buf[i_rsda++];
                    buf.id = rsda->GetIdentifier();
                    buf.name = rsda->GetName();
                    buf.ang.push_back(rsda->GetAngle());
                    buf.vel.push_back(rsda->GetVelocity());
                    buf.torque.push_back(rsda->GetTorque());
                }
            }

#ifdef CHRONO_FEA
            for (size_t i = 0; i < node_states.size(); ++i) {
                const auto& state = node_states[i];
                auto& buf = m_node_buf[i];
                const auto& p = state.pos;
                const auto& v = state.lin_vel;
                buf.pos.insert(buf.pos.end(), {p.x(), p.y(), p.z()});
                buf.lin_vel.insert(buf.lin_vel.end(), {v.x(), v.y(), v.z()});
                if (state.has_rot) {
                    const auto r = state.rot.GetCardanAnglesXYZ();
                    const auto& w = state.ang_vel;
                    buf.rot.insert(buf.rot.end(), {r.x(), r.y(), r.z()});
                    buf.ang_vel.insert(buf.ang_vel.end(), {w.x(), w.y(), w.z()});
                }
                if (state.has_slope) {
                    const auto& d = state.slope;
                    buf.slope.insert(buf.slope.end(), {d.x(), d.y(), d.z()});
                }
            }
#endif

            break;
        }
    }
}

#ifdef CHRONO_FEA

ChOutput::MeshNodeState ChOutput::GetMeshNodeState(const std::shared_ptr<fea::ChNodeFEAbase>& node) {
    MeshNodeState state;
    state.supported = false;
    state.has_rot = false;
    state.has_slope = false;
    state.rot = QUNIT;

    if (auto xyzrot = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(node)) {
        state.supported = true;
        state.pos = xyzrot->GetPos();
        state.lin_vel = xyzrot->GetPosDt();
        state.has_rot = true;
        state.rot = xyzrot->GetRot();
        state.ang_vel = xyzrot->GetAngVelParent();
    } else if (auto xyz = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(node)) {
        state.supported = true;
        state.pos = xyz->GetPos();
        state.lin_vel = xyz->GetPosDt();
        if (auto xyzD = std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(node)) {
            state.has_slope = true;
            state.slope = xyzD->GetSlope1();
        }
    }

    return state;
}

std::string ChOutput::GetMeshOutputName(const fea::ChMesh& mesh) {
    const auto& name = mesh.GetName();
    return name.empty() ? "mesh_" + std::to_string(mesh.GetIdentifier()) : name;
}

#endif

std::string ChOutput::GetFormatAsString(Format type) {
    switch (type) {
        case Format::NONE:
            return "NONE";
        case Format::ASCII:
            return "ASCII";
        case Format::HDF5:
            return "HDF5";
    }
    return "";
}

std::string ChOutput::GetModeAsString(Mode mode) {
    switch (mode) {
        case Mode::FRAMES:
            return "FRAMES";
        case Mode::SERIES:
            return "SERIES";
    }
    return "";
}

// -----------------------------------------------------------------------------

ChOutput::Settings::Settings() : format(ChOutput::Format::NONE), mode(ChOutput::Mode::FRAMES), fps(100) {}

ChOutput::Settings::Settings(const Settings& other) {
    format = other.format;
    mode = other.mode;
    fps = other.fps;
}

ChOutput::Settings& ChOutput::Settings::operator=(const Settings& other) {
    format = other.format;
    mode = other.mode;
    fps = other.fps;
    return *this;
}

#ifdef CHRONO_HAS_YAML

static ChOutput::Format ReadOutputFormat(const YAML::Node& a) {
    auto type = ChToUpper(a.as<std::string>());
    if (type == "ASCII")
        return ChOutput::Format::ASCII;
    if (type == "HDF5")
        return ChOutput::Format::HDF5;
    return ChOutput::Format::NONE;
}

static ChOutput::Mode ReadOutputMode(const YAML::Node& a) {
    auto mode = ChToUpper(a.as<std::string>());
    if (mode == "SERIES")
        return ChOutput::Mode::SERIES;
    if (mode == "FRAMES")
        return ChOutput::Mode::FRAMES;
    return ChOutput::Mode::FRAMES;
}

ChOutput::Settings::Settings(const YAML::Node& a) : Settings() {
    ChAssertAlways(a["format"]);
    format = ReadOutputFormat(a["format"]);
    #ifndef CHRONO_HAS_HDF5
    if (format == ChOutput::Format::HDF5) {
        std::cerr << "HDF5 output support not available.\nOutput disabled." << std::endl;
        format = ChOutput::Format::NONE;
        return;
    }
    #endif

    if (a["mode"])
        mode = ReadOutputMode(a["mode"]);
    if (a["fps"])
        fps = a["fps"].as<double>();
}

ChOutput::Settings ChOutput::Settings::Read(const YAML::Node& a) {
    Settings params(a);
    return params;
}

#endif

void ChOutput::Settings::PrintInfo() const {
    if (format == ChOutput::Format::NONE) {
        cout << "no output" << endl;
        return;
    }

    cout << "output" << endl;
    cout << "  format:               " << ChOutput::GetFormatAsString(format) << endl;
    cout << "  mode:                 " << ChOutput::GetModeAsString(mode) << endl;
    cout << "  output FPS:           " << fps << endl;
}

}  // end namespace chrono
