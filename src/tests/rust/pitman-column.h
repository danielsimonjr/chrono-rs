// Check #648 directly, before the solver can mask a projection error.
// The HMMWV arm's local hinge direction is +Z. Legacy runs deliberately
// reproduce the pre-fix world-axis input to ChShaftBodyRotation.
#pragma once

#include <memory>
#include <string>
#include <stdexcept>
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChSystem.h"

inline void CheckPitmanColumn(chrono::ChSystem& sys, bool legacy) {
    for (auto& item : sys.GetOtherPhysicsItems()) {
        auto coupling = std::dynamic_pointer_cast<chrono::ChShaftBodyRotation>(item);
        if (!coupling || coupling->GetName().find("_shaftA_to_arm") == std::string::npos)
            continue;
        if ((coupling->GetShaftDirection() - chrono::VECT_Z).Length() > 1e-12)
            throw std::runtime_error("Pitman shaft axis must be local to the arm");
        if (legacy)
            coupling->SetShaftDirection(coupling->GetBody()->GetRot().Rotate(chrono::VECT_Z));
        return;
    }
    throw std::runtime_error("Pitman shaft coupling missing");
}
