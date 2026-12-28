// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2020 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Aaron Young
// =============================================================================
//
// Class wrapping a vector into a GPS coordinate, along with helper functions
// to translate BezierCurves between vectors and GPS coordinates. There is
// some overlap between the functions here and those in ChGPSSensor, in the
// future they will share the same codebase, but for now take care when using
// both of them.
//
// =============================================================================

#include "chrono_synchrono/utils/SynGPSTools.h"

#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "chrono/core/ChTypes.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace chrono {
namespace synchrono {

SynGPSTools::SynGPSTools(const GPScoord& origin, std::shared_ptr<ChTerrain> terrain)
    : m_terrain(terrain), m_origin(origin) {
    if (!std::isfinite(origin.lat()) || !std::isfinite(origin.lon()) || !std::isfinite(origin.alt()))
        throw std::invalid_argument("A finite GPS origin is required");
    // Store origin info in radians, from degree-based GPScoord
    m_lat_origin = origin.lat_rad();
    m_lon_origin = origin.lon_rad();
    m_cos_origin = std::cos(m_lat_origin);
}
SynGPSTools::~SynGPSTools() {}

static void CheckRouteSize(size_t count, bool closed, const std::string& source) {
    const size_t minimum = closed ? 3 : 2;
    if (count < minimum)
        throw std::invalid_argument(source + ": " + (closed ? "closed" : "open") + " route has " +
                                    std::to_string(count) + " waypoints, expected at least " + std::to_string(minimum));
}

std::shared_ptr<ChBezierCurve> SynGPSTools::CurveFromGPS(std::vector<GPScoord>& gps_points,
                                                         double vert_offset,
                                                         bool closed) {
    CheckRouteSize(gps_points.size(), closed, "GPS");
    std::vector<ChVector3d> points;
    points.reserve(gps_points.size());
    for (const auto& gps : gps_points)
        points.push_back(To3DCartesian(gps, vert_offset));

    // Let ChBezierCurve compare the projected endpoints in metres and impose periodic boundary conditions.
    return chrono_types::make_shared<ChBezierCurve>(points, closed);
}

std::shared_ptr<ChBezierCurve> SynGPSTools::CurveFromGPS(const std::string& filename, double vert_offset, bool closed) {
    std::ifstream file(filename);
    if (!file)
        throw std::invalid_argument("Cannot open input file " + filename);

    std::string line;
    std::getline(file, line);
    std::istringstream header(line);
    int count, columns;
    if (!(header >> count) || !std::isspace(header.peek()) || !(header >> columns) || count < 0 ||
        !(header >> std::ws).eof() || (columns != 2 && columns != 3 && columns != 9))
        throw std::invalid_argument(filename + ":1: expected a waypoint count and column count (2, 3 or 9)");

    if (columns != 2)
        return ChBezierCurve::Read(filename, closed);

    CheckRouteSize(count, closed, filename);
    std::vector<GPScoord> gps;
    for (int i = 0; i < count; ++i) {
        std::getline(file, line);
        std::istringstream row(line);
        double lat, lon;
        if (!file || !(row >> lat) || !std::isspace(row.peek()) || !(row >> lon) || !(row >> std::ws).eof() ||
            !std::isfinite(lat) || !std::isfinite(lon))
            throw std::invalid_argument(filename + ":" + std::to_string(i + 2LL) + ": expected 2 finite coordinates");
        gps.emplace_back(lat, lon);
    }
    if (!(file >> std::ws).eof() || file.bad())
        throw std::invalid_argument(filename + ": unexpected data after the last waypoint");

    return CurveFromGPS(gps, vert_offset, closed);
}

// TODO Add support for altitude
ChVector3d SynGPSTools::To3DCartesian(const GPScoord& gps, double height) const {
    if (!std::isfinite(gps.lat()) || !std::isfinite(gps.lon()) || !std::isfinite(gps.alt()) || !std::isfinite(height))
        throw std::invalid_argument("GPS coordinates and height must be finite");
    if (!m_terrain)
        throw std::invalid_argument("GPS projection requires terrain");
    auto lat_rad = gps.lat_rad();
    auto lon_rad = gps.lon_rad();

    // x is East, y is North
    double delta = std::fmod(lon_rad - m_lon_origin, CH_2PI);
    // Separate radian conversions can round an exact half-turn past pi.
    const double degrees = std::fmod(gps.lon() - m_origin.lon(), 360.0);
    if (std::abs(degrees) == 180.0)
        delta = std::copysign(CH_PI, degrees);
    else if (delta > CH_PI)
        delta -= CH_2PI;
    else if (delta < -CH_PI)
        delta += CH_2PI;
    auto x = EARTH_RADIUS * delta * m_cos_origin;
    auto y = EARTH_RADIUS * (lat_rad - m_lat_origin);

    if (!std::isfinite(x) || !std::isfinite(y))
        throw std::invalid_argument("Nonfinite projected GPS coordinate");
    auto z = m_terrain->GetHeight({x, y, 0}) + height;
    if (!std::isfinite(z))
        throw std::invalid_argument("Nonfinite projected GPS height");
    return {x, y, z};
}

}  // namespace synchrono
}  // namespace chrono
