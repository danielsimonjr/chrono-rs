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
// Check the actual fluid cells removed by a 2D surface, even for equal-size layers.
// =============================================================================

#include <array>
#include <cmath>
#include <iostream>
#include <set>

#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace {

constexpr double spacing = 0.05;

std::shared_ptr<ChContactSurfaceMesh> Surface(double z) {
    auto face = chrono_types::make_shared<ChTriangleMeshConnected>();
    face->AddTriangle({0, 0, z}, {0.09, 0, z}, {0, 0.09, z});
    auto surface = chrono_types::make_shared<ChContactSurfaceMesh>(chrono_types::make_shared<ChContactMaterialSMC>());
    surface->ConstructFromTrimesh(face);
    return surface;
}

using Pattern = BcePatternMesh2D;

struct Case {
    Pattern checked;
    bool checked_remove;
    Pattern other;
    bool other_remove;
    int bottom;
    size_t num_solid;
};

bool Check(const Case& test, NodeDirectionsMode directions, bool checked_first) {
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
    auto first = Surface(0.2);
    auto second = Surface(0.35);
    for (bool checked : {checked_first, !checked_first}) {
        problem.SetBcePattern2D(checked ? test.checked : test.other,
                                checked ? test.checked_remove : test.other_remove);
        problem.AddFeaSurface(checked ? first : second, checked);
    }
    problem.Construct(ChVector3d(0.4, 0.4, 0.4), VNULL, BoxSide::NONE);
    problem.SetComputationalDomain(ChAABB(ChVector3d(-1, -1, -1), ChVector3d(1, 1, 1)));
    problem.Initialize();

    // Six cells per triangle, three layers. The checked triangle faces +Z.
    std::set<std::array<int, 3>> expected;
    for (int x = -4; x <= 4; ++x)
        for (int y = -4; y <= 4; ++y)
            for (int z = 0; z <= 8; ++z)
                if (z < test.bottom || z >= test.bottom + 3 || x < 0 || y < 0 || x + y > 2)
                    expected.insert({x, y, z});

    auto sph = problem.GetFluidSystemSPH();
    auto positions = sph->GetParticlePositions(MarkerGroup::FLUID);
    auto solid = sph->GetParticlePositions(MarkerGroup::SOLID).size();
    auto cell = [](double x) { return static_cast<int>(std::lround(x / spacing)); };
    for (const auto& p : positions)
        expected.erase({cell(p.x()), cell(p.y()), cell(p.z())});
    if (solid == test.num_solid && positions.size() == 711 && expected.empty())
        return true;
    std::cerr << "Checked first = " << checked_first << ", bottom = " << test.bottom << ", direction mode = "
              << int(directions) << ", solid markers = " << solid << " (expected " << test.num_solid
              << "), fluid particles = " << positions.size() << ", missing cells = " << expected.size() << std::endl;
    return false;
}

}  // namespace

int main() {
    const Case cases[] = {{Pattern::CENTERED, true, Pattern::CENTERED, false, 3, 30},
                          {Pattern::INWARD, false, Pattern::CENTERED, true, 2, 30},
                          {Pattern::OUTWARD, false, Pattern::CENTERED, true, 4, 30},
                          {Pattern::CENTERED, true, Pattern::CENTERED, true, 3, 24},
                          {Pattern::CENTERED, false, Pattern::CENTERED, false, 3, 36}};
    int failures = 0;
    for (const auto& test : cases)
        for (auto directions : {NodeDirectionsMode::NONE, NodeDirectionsMode::AVERAGE})
            for (bool checked_first : {true, false})
                if (!Check(test, directions, checked_first))
                    ++failures;
    return failures ? 1 : 0;
}
