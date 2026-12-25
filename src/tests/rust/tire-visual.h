// The records of tire-visual.sh and models-tire-visual.sh: the visualization assets that a wheel and a tire put on
// their spindle, for every wheel offset, side and visualization type. Row layout: see tire-visual.sh.
// Needs -fno-access-control.
#pragma once

#include <iostream>
#include <memory>
#include <string>

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.h"

namespace tirevisual {
using namespace chrono;
using namespace chrono::vehicle;

inline int mesh_index(const std::string& name, const std::string& left, const std::string& right) {
    if (name.empty())
        return -1;
    return name == left ? 0 : name == right ? 1 : 2;
}

// Record 0 and the twelve records 1 of tire i. `tire` and `wheel` make new parts; `files` gives the left and right mesh
// file names of the class of the tire.
template <class T, class W, class F>
void records(int i, T make_tire, W make_wheel, F files) {
    for (double offset : {0.0, 0.1})
        for (int side = 0; side < 2; side++)
            for (auto vis : {VisualizationType::PRIMITIVES, VisualizationType::MESH, VisualizationType::COLLISION}) {
                ChSystemNSC sys;
                auto spindle = chrono_types::make_shared<ChSpindle>();
                sys.AddBody(spindle);
                std::shared_ptr<ChWheel> wheel = make_wheel();
                std::shared_ptr<ChTire> tire = make_tire();
                wheel->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
                wheel->SetTire(tire);
                tire->Initialize(wheel);
                if (offset == 0 && side == 0 && vis == VisualizationType::PRIMITIVES) {
                    auto element = std::dynamic_pointer_cast<ChForceElementTire>(tire);
                    std::cout << 0 << ',' << i << ',' << (element ? element->GetVisualizationWidth() : tire->GetWidth())
                              << ',' << tire->GetRadius() << '\n';
                }
                wheel->AddVisualizationAssets(vis);
                tire->AddVisualizationAssets(vis);
                const std::pair<std::string, std::string> names = files(*tire);
                std::cout << 1 << ',' << i << ',' << offset << ',' << side << ',' << int(vis) << ','
                          << mesh_index(tire->GetMeshFilename(), names.first, names.second) << ','
                          << mesh_index(wheel->GetMeshFilename(), wheel->m_vis_mesh_file, "");
                auto model = spindle->GetVisualModel();
                const auto& shapes = model->GetShapeInstances();
                std::cout << ',' << shapes.size();
                for (const auto& s : shapes) {
                    auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                    const auto& fr = s.frame;
                    std::cout << ',' << (cyl ? 0 : 1);
                    for (int k = 0; k < 3; k++)
                        std::cout << ',' << fr.GetPos()[k];
                    for (int k = 0; k < 4; k++)
                        std::cout << ',' << fr.GetRot()[k];
                    std::cout << ',' << (cyl ? cyl->GetRadius() : 0) << ',' << (cyl ? cyl->GetHeight() : 0);
                }
                tire->RemoveVisualizationAssets();
                wheel->RemoveVisualizationAssets();
                std::cout << ',' << model->GetShapeInstances().size() << '\n';
            }
}
}  // namespace tirevisual
