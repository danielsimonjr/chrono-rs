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
// Check that each 1D FSI mesh removes embedded particles with its own cross section.
// =============================================================================

#include <array>
#include <cmath>
#include <iostream>
#include <set>

#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace {

constexpr double spacing = 0.05;

std::shared_ptr<ChMesh> Cable(double x, double top, int segments) {
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
    std::shared_ptr<ChNodeFEAxyzD> previous;
    for (int i = 0; i <= segments; ++i) {
        auto position = ChVector3d(x, 0, top + (0.06 - top) * i / segments);
        auto node = chrono_types::make_shared<ChNodeFEAxyzD>(position, ChVector3d(0, 0, -1));
        mesh->AddNode(node);
        if (previous) {
            auto element = chrono_types::make_shared<ChElementCableANCF>();
            element->SetNodes(previous, node);
            element->SetSection(section);
            mesh->AddElement(element);
        }
        previous = node;
    }
    return mesh;
}

struct Case {
    bool short_remove;
    bool long_remove;
    BcePatternMesh1D long_pattern;
    size_t num_solid;
};

bool Check(const Case& test, NodeDirectionsMode directions, bool short_first) {
    ChSystemSMC system;
    ChFsiProblemCartesian problem(spacing, &system);
    problem.SetVerbose(false);
    ChFsiFluidSystemSPH::FluidProperties fluid;
    fluid.density = 1000;
    fluid.viscosity = 1;
    problem.SetCfdSPH(fluid);
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = spacing;
    params.num_bce_layers = 3;
    params.max_velocity = 3;
    problem.SetSPHParameters(params);
    problem.SetStepSizeCFD(1e-4);
    problem.SetStepsizeMBD(1e-4);
    problem.UseNodeDirections(directions);

    auto short_cable = Cable(0.12, 0.25, 1);
    auto long_cable = Cable(0, 0.34, 2);
    system.Add(short_cable);
    system.Add(long_cable);
    for (bool checked : {short_first, !short_first}) {
        problem.SetBcePattern1D(checked ? BcePatternMesh1D::STAR : test.long_pattern,
                                checked ? test.short_remove : test.long_remove);
        problem.AddFeaMesh(checked ? short_cable : long_cable, checked);
    }
    problem.Construct(ChVector3d(0.4, 0.4, 0.4), VNULL, BoxSide::NONE);
    problem.SetComputationalDomain(ChAABB(ChVector3d(-1, -1, -1), ChVector3d(1, 1, 1)));
    problem.Initialize();

    // Only the short cable displaces fluid. Its five axial stations each remove
    // the center and its four neighbours, even when the solid omits the center.
    std::set<std::array<int, 3>> expected;
    for (int x = -4; x <= 4; ++x)
        for (int y = -4; y <= 4; ++y)
            for (int z = 0; z <= 8; ++z)
                if (z < 1 || z > 5 || std::abs(x - 2) + std::abs(y) > 1)
                    expected.insert({x, y, z});

    auto sph = problem.GetFluidSystemSPH();
    auto positions = sph->GetParticlePositions(MarkerGroup::FLUID);
    auto solid = sph->GetParticlePositions(MarkerGroup::SOLID).size();
    auto cell = [](double x) { return static_cast<int>(std::lround(x / spacing)); };
    for (const auto& p : positions)
        expected.erase({cell(p.x()), cell(p.y()), cell(p.z())});
    if (solid == test.num_solid && positions.size() == 704 && expected.empty())
        return true;

    std::cerr << "Short first = " << short_first << ", direction mode = " << int(directions)
              << ", solid markers = " << solid << " (expected " << test.num_solid << "), fluid particles = "
              << positions.size() << ", missing cells = " << expected.size() << std::endl;
    return false;
}

}  // namespace

int main() {
    const Case cases[] = {{true, false, BcePatternMesh1D::STAR, 55}, {true, true, BcePatternMesh1D::STAR, 48},
                          {false, false, BcePatternMesh1D::STAR, 60}, {false, true, BcePatternMesh1D::FULL, 81}};
    int failures = 0;
    for (const auto& test : cases)
        for (auto directions : {NodeDirectionsMode::NONE, NodeDirectionsMode::AVERAGE})
            for (bool short_first : {true, false})
                if (!Check(test, directions, short_first))
                    ++failures;
    return failures ? 1 : 0;
}
