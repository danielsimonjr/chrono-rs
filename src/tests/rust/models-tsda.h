// Spring and shock force functors of the chrono_models suspension classes as
// the keys of ReadTSDAFunctorJSON, for the models-*.sh generators. Needs
// -fno-access-control to read the protected members of the functors.
// Stop curves other than those of enable_stops (set_stops) are written with
// the port keys "Bump Stop Curve Data" and "Rebound Stop Curve Data", which
// the C++ JSON template ignores: it applies the curve of enable_stops.
#pragma once

#include <memory>
#include <string>

#include "chrono/utils/ChForceFunctors.h"
#include "models-doc.h"

namespace modeldoc {
using namespace chrono;

inline std::vector<std::pair<double, double>> table(const ChFunctionInterp& f) {
    std::vector<std::pair<double, double>> t;
    for (auto& p : f.GetTable())
        t.push_back(p);
    return t;
}

// Whether the bump and rebound tables of a spring are those of enable_stops.
inline bool default_stops(const utils::SpringForce& s) {
    utils::LinearSpringForce probe(0);
    probe.enable_stops(0, 1);
    return table(s.m_bump) == table(probe.m_bump) && table(s.m_rebound) == table(probe.m_rebound);
}

// Spring keys: rest length, coefficient or curve, preload, stops and their
// curves. Returns false when the stop curves are not those of enable_stops.
inline bool spring(Doc& d, const std::string& p, ChLinkTSDA::ForceFunctor* f, double rest) {
    auto* s = dynamic_cast<utils::SpringForce*>(f);
    if (!s)
        throw std::runtime_error("unsupported spring functor");
    d.n(p + "|Free Length", rest);
    if (auto* l = dynamic_cast<utils::LinearSpringForce*>(f))
        d.n(p + "|Spring Coefficient", l->m_k);
    else if (auto* n = dynamic_cast<utils::NonlinearSpringForce*>(f))
        d.t(p + "|Spring Curve Data", table(n->m_mapK));
    else
        throw std::runtime_error("unsupported spring functor");
    d.n(p + "|Preload", s->m_P);
    if (s->m_stops) {
        d.n(p + "|Minimum Length", s->m_min_length);
        d.n(p + "|Maximum Length", s->m_max_length);
        if (default_stops(*s))
            return true;
        d.t(p + "|Bump Stop Curve Data", table(s->m_bump));
        d.t(p + "|Rebound Stop Curve Data", table(s->m_rebound));
        return false;
    }
    return true;
}

// Damper keys of the linear and tabulated dampers.
inline void damper(Doc& d, const std::string& p, ChLinkTSDA::ForceFunctor* f) {
    if (auto* l = dynamic_cast<utils::LinearDamperForce*>(f))
        d.n(p + "|Damping Coefficient", l->m_c);
    else if (auto* n = dynamic_cast<utils::NonlinearDamperForce*>(f))
        d.t(p + "|Damping Curve Data", table(n->m_mapC));
    else
        throw std::runtime_error("unsupported damper functor");
}
}  // namespace modeldoc
