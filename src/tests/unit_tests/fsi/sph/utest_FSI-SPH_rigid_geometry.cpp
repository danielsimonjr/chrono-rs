// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
//
// Reject unsupported components before registering any part of a rigid SPH boundary (#742).
//
// =============================================================================

#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fsi/ChFsiInterface.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"

using namespace chrono;
using namespace chrono::fsi::sph;

int main() {
    ChSystemSMC mbs;
    ChFsiProblemCartesian problem(0.25, &mbs);
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = 0.25;
    params.num_bce_layers = 2;
    problem.SetSPHParameters(params);
    auto system = problem.GetFsiSystemSPH();
    auto body = chrono_types::make_shared<ChBody>();
    mbs.AddBody(body);
    const auto before = body->AddAccumulator();

    auto rejected = [&](bool mixed, bool cone, bool direct) {
        auto geometry = chrono_types::make_shared<utils::ChBodyGeometry>();
        if (mixed)
            geometry->coll_spheres.emplace_back(ChVector3d(4, 0, 0), 0.75);
        if (cone) {
            geometry->coll_cones.emplace_back(VNULL, QUNIT, 1.0, 2.0);
        } else {
            auto& group = geometry->coll_hulls.emplace_back();
            group.hulls.push_back({VNULL, VECT_X, VECT_Y, VECT_Z});
        }
        try {
            if (direct)
                system->AddRigidBody(body, geometry, false);
            else
                problem.AddRigidBody(body, geometry, true, mixed);
        } catch (const std::invalid_argument& error) {
            return std::string(error.what()).find(cone ? "cone" : "hull") != std::string::npos &&
                   system->GetFsiInterface().GetNumBodies() == 0 && !problem.IsFsiSolid(body);
        }
        return false;
    };

    for (bool direct : {false, true}) {
        if (!rejected(false, false, direct) || !rejected(true, false, direct) || !rejected(false, true, direct)) {
            std::cerr << "Unsupported geometry was accepted or left a partial registration\n";
            return 1;
        }
    }

    auto geometry = chrono_types::make_shared<utils::ChBodyGeometry>();
    geometry->coll_spheres.emplace_back(VNULL, 0.75);
    problem.AddRigidBody(body, geometry, false);
    auto& bodies = system->GetFsiInterface().GetBodies();
    if (bodies.size() != 1 || bodies[0]->index != 0 || bodies[0]->fsi_accumulator != before + 1 ||
        !problem.IsFsiSolid(body) || problem.GetNumBCE(body) != 122) {
        std::cerr << "Failed registration affected a subsequent sphere\n";
        return 1;
    }

    // Use the same cube as the YAML control, with a supported triangle boundary.
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
                                 {-1, -1, 1},  {1, -1, 1},  {1, 1, 1},  {-1, 1, 1}};
    mesh->GetIndicesVertices() = {{0, 3, 2}, {0, 2, 1}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                                  {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    auto cube = chrono_types::make_shared<ChBody>();
    mbs.AddBody(cube);
    auto boundary = chrono_types::make_shared<utils::ChBodyGeometry>();
    boundary->coll_meshes.emplace_back(VNULL, QUNIT, mesh);
    problem.AddRigidBody(cube, boundary, true);
    if (problem.GetNumBCE(cube) != 448) {
        std::cerr << "Triangle mesh marker count changed\n";
        return 1;
    }

    auto cloud = chrono_types::make_shared<ChBody>();
    mbs.AddBody(cloud);
    problem.AddRigidBody(cloud, std::vector<ChVector3d>{VECT_X, VECT_Z}, ChFramed(), false);
    if (problem.GetNumBCE(cloud) != 2 || bodies.size() != 3 || bodies[2]->index != 2) {
        std::cerr << "Explicit markers changed\n";
        return 1;
    }

    // Cartesian sampling is local to one registration, including when the same geometry is shared (#741).
    auto grid = chrono_types::make_shared<ChBody>();
    auto cylinder = chrono_types::make_shared<ChBody>();
    auto polar = chrono_types::make_shared<ChBody>();
    mbs.AddBody(grid);
    mbs.AddBody(cylinder);
    mbs.AddBody(polar);
    problem.AddRigidBody(grid, geometry, false, true);
    problem.AddRigidBodyCylinderX(cylinder, ChFramed(), 0.75, 1.5, true);
    problem.AddRigidBody(polar, geometry, false);
    if (problem.GetNumBCE(body) != 122 || problem.GetNumBCE(grid) != 150 || problem.GetNumBCE(cylinder) != 200 ||
        problem.GetNumBCE(polar) != 122 || bodies.size() != 6 || bodies[5]->index != 5) {
        std::cerr << "Per-body Cartesian marker selection changed another registration\n";
        return 1;
    }
    return 0;
}
