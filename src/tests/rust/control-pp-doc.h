// Pure-pursuit steering controller with the documented behaviour, for the Rust control fixtures.
// The compiled ChPathSteeringControllerPP::OnAdvance (src/chrono_vehicle/utils/ChSteeringController.cpp) never calls
// the path tracker and passes the area of a cross product to sin. This class overrides the two lines: the target is
// the closest path point to the sentinel, and alpha is the signed angle between the heading and the target.
// Every other line is the compiled one. Parameters that the compiled class keeps private are copied.
#pragma once
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include "chrono/core/ChBezierCurve.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_vehicle/ChWorldFrame.h"
#include "chrono_vehicle/utils/ChSteeringController.h"

namespace chrono {
namespace vehicle {

struct PpDoc : public ChPathSteeringControllerPP {
    double kdd = 0, vstart = 2, wheelbase, dmax;
    PpDoc(std::shared_ptr<ChBezierCurve> path, double max_angle, double base)
        : ChPathSteeringControllerPP(path, max_angle, base), wheelbase(base), dmax(max_angle) {}
    PpDoc(const std::string& file, std::shared_ptr<ChBezierCurve> path, double max_angle, double base)
        : ChPathSteeringControllerPP(file, path, max_angle, base), wheelbase(base), dmax(max_angle) {}
    void CalcTargetLocation() override {
        ChFrame<> tnb;
        double curvature;
        m_tracker->CalcClosestPoint(m_sentinel, tnb, curvature);
        m_target = tnb.GetPos();
    }
    double OnAdvance(const ChFrameMoving<>& f, double time, double step) override {
        const double u = Vdot(f.GetPosDt(), f.GetRotMat().GetAxisX());
        const double dist = std::max(kdd * u, m_dist);
        m_sentinel = f.TransformPointLocalToParent(dist * ChWorldFrame::Forward());
        CalcTargetLocation();
        ChVector3d head = f.GetRotMat().GetAxisX();
        ChWorldFrame::Project(head);
        head.Normalize();
        ChVector3d to_target = m_target - f.GetPos();
        ChWorldFrame::Project(to_target);
        const double ascale = ChFunctionSineStep::Eval(u, 0.0, 0.0, vstart, 1.0);
        const double alpha = ascale * std::atan2(Vdot(Vcross(head, to_target), ChWorldFrame::Vertical()), Vdot(head, to_target));
        double delta = std::atan(2.0 * wheelbase * std::sin(alpha) / (wheelbase + dist));
        delta = ChClamp(delta, -dmax, dmax);
        return delta / dmax;
    }
    void OnReset(const ChFrameMoving<>& f) override {}
};

}  // namespace vehicle
}  // namespace chrono
