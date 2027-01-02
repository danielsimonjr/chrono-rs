#!/usr/bin/env bash
# Usage: bash track-band.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Band track parts of Chrono::Vehicle against the real classes.
# Headerless cpp.csv. Every row starts with: group, case.
#   group 0, band shoe: five varied inputs (tooth base length, tooth tip length, tooth height, web thickness,
#     tooth arc radius), then the numbers of BandShoe::to_numbers. The shoe is a real TrackShoeBandBushing built from
#     the M113 file with the five values replaced. The pitch and the guide pin point come from the real object. The
#     tooth arcs, the profile points and the three contact boxes come from the real lines of ChTrackShoeBand
#     (CalcCircleCenter, the arc lines of Construct, ProfilePoints and AddShoeContact, copied from the source file by
#     sed) running against the getters of that shoe; the boxes are read back from a real ChBody. The flag is 0 and
#     the rest zeros when an arc has a non-finite value.
#   group 1, band sprocket profile: six varied inputs (teeth, outer radius, base width, tip width, tooth depth, arc
#     radius), a flag (1 when every number of the profile is finite), the piece count and 8 numbers per piece:
#     0, segment start xyz, end xyz, 0 or 1, arc origin xyz, radius, angle1, angle2, counterclockwise flag. The
#     profile is the real ChSprocketBand::GetProfile of a real SprocketBand built from the M113 file.
#   group 2, bending spring: stiffness, damping, preload, angle, rate and the value of the real
#     ChTrackAssemblySegmented::TrackBendingFunctor (protected: reached through a derived class). The committed rows
#     with an angle below -pi are historical: before #1038 the functor used the opposite angle there. This script now
#     writes the torque at angle + 2 pi. Keep the committed rows when you regenerate the file.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
shoe_cpp="$root/src/chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBand.cpp"
cat > "$out/band.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono_vehicle/ChSubsysDefs.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketBand.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandBushing.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static void Put(double v) { csv << ',' << v; }
static void Vec(const ChVector3d& v) { Put(v.x()); Put(v.y()); Put(v.z()); }
static void Mat(const ChContactMaterialData& m) { Put(m.mu); Put(m.cr); Put(m.kn); Put(m.gn); }

// Lines copied from ChTrackShoeBand.cpp.
CPP
sed -n '/^static ChVector2d CalcCircleCenter/,/^}/p' "$shoe_cpp" >> "$out/band.cpp"
cat >> "$out/band.cpp" <<'CPP'

// The members of the real shoe that the copied lines read.
struct Shoe : public TrackShoeBandBushing {
    using TrackShoeBandBushing::TrackShoeBandBushing;
    const ChContactMaterialData& Pad() const { return m_pad_matinfo; }
    const ChContactMaterialData& Body() const { return m_body_matinfo; }
    const ChContactMaterialData& Guide() const { return m_guide_matinfo; }
    const ChContactMaterialData& Tooth() const { return m_tooth_matinfo; }
    ChVector3d Lateral() const { return GetLateralContactPoint(); }
    double Pitch() const { return GetPitch(); }
};

// Stands in for ChTrackShoeBand: the getters come from the real shoe.
struct Stub {
    Shoe& s;
    explicit Stub(Shoe& shoe) : s(shoe) {}
    double GetToothBaseLength() const { return s.GetToothBaseLength(); }
    double GetToothTipLength() const { return s.GetToothTipLength(); }
    double GetToothHeight() const { return s.GetToothHeight(); }
    double GetToothArcRadius() const { return s.GetToothArcRadius(); }
    double GetWebThickness() const { return s.GetWebThickness(); }
    double GetBeltWidth() const { return s.GetBeltWidth(); }
    double GetTreadLength() const { return s.GetTreadLength(); }
    double GetTreadThickness() const { return s.GetTreadThickness(); }
    double GetGuideBoxOffsetX() const { return s.GetGuideBoxOffsetX(); }
    ChVector3d GetGuideBoxDimensions() const { return s.GetGuideBoxDimensions(); }
    ChVector2d m_center_p, m_center_m;
    double m_center_p_arc_start, m_center_p_arc_end, m_center_m_arc_start, m_center_m_arc_end;
    std::shared_ptr<ChBody> m_shoe = std::make_shared<ChBody>();
    ChContactMaterialData m_pad_matinfo, m_body_matinfo, m_guide_matinfo;
    void Arcs();
    int ProfilePoints(std::vector<ChVector2d>& points, std::vector<ChVector2d>& normals);
    void AddShoeContact(ChContactMethod contact_method);
};

void Stub::Arcs() {
CPP
sed -n '/^    \/\/ Cache the positive (+x) tooth arc/,/^    \/\/ Express the tread body location/p' "$shoe_cpp" | sed '$d' >> "$out/band.cpp"
echo "}" >> "$out/band.cpp"
sed -n '/^int ChTrackShoeBand::ProfilePoints/,/^}/p' "$shoe_cpp" | sed 's/ChTrackShoeBand::ProfilePoints/Stub::ProfilePoints/' >> "$out/band.cpp"
sed -n '/^void ChTrackShoeBand::AddShoeContact/,/^}/p' "$shoe_cpp" | sed 's/ChTrackShoeBand::AddShoeContact/Stub::AddShoeContact/' >> "$out/band.cpp"
cat >> "$out/band.cpp" <<'CPP'

struct Probe : public ChTrackAssemblySegmented {
    static double Eval(double k, double c, double t, double angle, double vel) {
        TrackBendingFunctor f(k, c, t);
        ChLinkRSDA link;
        return f.evaluate(0, 0, angle, vel, link);
    }
};

static void Replace(rapidjson::Document& d, const char* section, const char* key, double v) {
    d[section][key].SetDouble(v);
}

static void ShoeCase(int index, double base, double tip, double height, double web, double arc) {
    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile("M113/track_shoe/M113_TrackShoeBandBushing.json"), d);
    Replace(d, "Tread", "Tooth Base Length", base);
    Replace(d, "Tread", "Tooth Tip Length", tip);
    Replace(d, "Tread", "Tooth Height", height);
    Replace(d, "Web", "Thickness", web);
    Replace(d, "Tread", "Tooth Arc Radius", arc);
    // The shoe object is leaked: its base class releases a body that was never created.
    Shoe& s = *new Shoe(d);
    csv << 0 << ',' << index;
    for (double v : {base, tip, height, web, arc}) Put(v);
    Put(s.GetBeltWidth()); Put(s.GetHeight()); Put(s.GetTreadMass()); Vec(s.GetTreadInertia());
    Put(s.GetTreadLength()); Put(s.GetTreadThickness()); Put(s.GetToothTipLength()); Put(s.GetToothBaseLength());
    Put(s.GetToothWidth()); Put(s.GetToothHeight()); Put(s.GetToothArcRadius()); Put(s.GetNumWebSegments());
    Put(s.GetWebMass()); Vec(s.GetWebInertia()); Put(s.GetWebLength()); Put(s.GetWebThickness());
    Vec(s.GetGuideBoxDimensions()); Put(s.GetGuideBoxOffsetX());
    auto b = s.GetBushingData();
    for (double v : {b->K_lin, b->D_lin, b->K_rot, b->D_rot, b->K_lin_dof, b->D_lin_dof, b->K_rot_dof, b->D_rot_dof}) Put(v);
    Mat(s.Pad()); Mat(s.Body()); Mat(s.Guide()); Mat(s.Tooth());
    Put(s.Pitch()); Vec(s.Lateral());
    Stub stub(s);
    stub.m_pad_matinfo = s.Pad();
    stub.m_body_matinfo = s.Body();
    stub.m_guide_matinfo = s.Guide();
    stub.Arcs();
    const double arcs[8] = {stub.m_center_p.x(), stub.m_center_p.y(), stub.m_center_p_arc_start, stub.m_center_p_arc_end,
                            stub.m_center_m.x(), stub.m_center_m.y(), stub.m_center_m_arc_start, stub.m_center_m_arc_end};
    bool ok = true;
    for (double v : arcs) ok = ok && std::isfinite(v);
    if (!ok) {
        Put(0);
        for (int i = 0; i < 8 + 36 + 18; i++) Put(0);
        csv << '\n';
        return;
    }
    Put(1);
    for (double v : arcs) Put(v);
    std::vector<ChVector2d> points, normals;
    stub.ProfilePoints(points, normals);
    for (size_t i = 0; i < points.size(); i++) { Put(points[i].x()); Put(points[i].y()); Put(normals[i].x()); Put(normals[i].y()); }
    stub.AddShoeContact(ChContactMethod::NSC);
    const auto& shapes = stub.m_shoe->GetCollisionModel()->GetShapeInstances();
    if (shapes.size() != 3) throw std::runtime_error("three contact boxes expected");
    for (const auto& inst : shapes) {
        auto box = std::static_pointer_cast<ChCollisionShapeBox>(inst.shape);
        Vec(inst.frame.GetPos());
        Vec(2. * box->GetGeometry().GetHalflengths());
    }
    csv << '\n';
}

static void SprocketCase(int index, double teeth, double outer, double base, double tip, double depth, double arc) {
    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile("M113/sprocket/M113_SprocketBand_Left.json"), d);
    d["Number Teeth"].SetInt(int(teeth));
    Replace(d, "Profile", "Outer Radius", outer);
    Replace(d, "Profile", "Base Width", base);
    Replace(d, "Profile", "Tip Width", tip);
    Replace(d, "Profile", "Tooth Depth", depth);
    Replace(d, "Profile", "Arc Radius", arc);
    // ChSprocket::~ChSprocket dereferences the null gear body of a sprocket that was never initialised.
    SprocketBand& s = *new SprocketBand(d);
    auto path = s.GetProfile();
    bool ok = true;
    std::vector<std::vector<double>> pieces;
    for (size_t k = 0; k < path->GetSubLinesCount(); ++k) {
        auto line = path->GetSubLineN(k);
        std::vector<double> p;
        if (auto a = std::dynamic_pointer_cast<ChLineArc>(line)) {
            p = {1, a->origin.pos.x(), a->origin.pos.y(), a->origin.pos.z(), a->radius, a->angle1, a->angle2, double(a->counterclockwise)};
        } else {
            auto A = line->GetEndA(), B = line->GetEndB();
            p = {0, A.x(), A.y(), A.z(), B.x(), B.y(), B.z(), 0};
        }
        for (double v : p) ok = ok && std::isfinite(v);
        pieces.push_back(p);
    }
    csv << 1 << ',' << index;
    for (double v : {teeth, outer, base, tip, depth, arc}) Put(v);
    Put(ok);
    Put(ok ? pieces.size() : 0);
    if (ok) for (const auto& p : pieces) for (double v : p) Put(v);
    csv << '\n';
}

int main(int argc, char** argv) {
    if (argc < 3) throw std::runtime_error("usage: band CSV DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/vehicle/");
    // Tooth base, tip, height, web thickness, arc radius. The file values come first.
    const double shoes[][5] = {
        {0.055016, 0.013104, 0.04004, 0.019552, 0.05616},   // M113 file
        {0.055016, 0.013104, 0.04004, 0.019552, 0.08},      // flatter arc
        {0.055016, 0.013104, 0.04004, 0.019552, 0.5},       // nearly straight flank
        {0.055016, 0.013104, 0.04004, 0.019552, 0.02},      // arc too small for the chord: no centre
        {0.055016, 0.055016, 0.04004, 0.019552, 0.05616},   // vertical flank
        {0.055016, 0.07, 0.04004, 0.019552, 0.05616},       // tip wider than the base
        {0.055016, 0.013104, 0.02, 0.03, 0.05616},          // lower tooth, thicker web
        {0.08, 0.02, 0.05, 0.01, 0.07},
        {0.03, 0.01, 0.05, 0.01, 0.03},
        {0.055016, 0.013104, 1e-9, 0.019552, 0.05616}};     // almost horizontal flank
    for (int i = 0; i < 10; i++) ShoeCase(i, shoes[i][0], shoes[i][1], shoes[i][2], shoes[i][3], shoes[i][4]);
    // Teeth, outer radius, base width, tip width, tooth depth, arc radius.
    const double sprockets[][6] = {
        {17, 0.24, 0.055, 0.0133, 0.0402, 0.264},   // M113 file
        {10, 0.3, 0.055, 0.0133, 0.0402, 0.264},
        {17, 0.24, 0.055, 0.02, 0.0402, 0.2},
        {17, 0.24, 0.055, 0.0133, 0.0402, 0.02},    // arc too small: no centre
        {3, 0.24, 0.055, 0.0133, 0.0402, 0.264},
        {17, 0.24, 0.6, 0.0133, 0.0402, 0.264},     // base wider than the gear
        {1, 0.24, 0.055, 0.0133, 0.0402, 0.264},    // one tooth
        {40, 0.5, 0.05, 0.05, 0.03, 0.3}};          // tip as wide as the base
    for (int i = 0; i < 8; i++)
        SprocketCase(i, sprockets[i][0], sprockets[i][1], sprockets[i][2], sprockets[i][3], sprockets[i][4], sprockets[i][5]);
    int n = 0;
    for (double k : {1000., 100.})
        for (double c : {10., 1.})
            for (double t : {0., 5.})
                for (double angle : {-1., 0., 0.5, 3., 3.14159265358979323846, -3.14159265358979323846, 3.5, 4., -3.5, -4., -5., -6., 7., -7.})
                    for (double rate : {0., -1., 2.5}) {
                        csv << 2 << ',' << n++;
                        for (double v : {k, c, t, angle, rate, Probe::Eval(k, c, t, angle, rate)}) Put(v);
                        csv << '\n';
                    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/band.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/band"
"$out/band" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
