// Extra prescribed-state checks for models-feda-tire.sh. Built with
// -fno-access-control to inspect the inputs of the vertical and slip laws.
#pragma once

namespace pac02 {
using namespace chrono;
using namespace chrono::vehicle;

static void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}

static bool close(double a, double b) {
    return std::abs(a - b) < 1e-12 * std::max(1., std::abs(b));
}

static std::string replace(std::string text, const std::string& from, const std::string& to) {
    const auto pos = text.find(from);
    check(pos != std::string::npos, "missing regression input");
    return text.replace(pos, from.size(), to);
}

static std::vector<rig::Row> pressure_rows(double radius) {
    const double z = radius - 0.025;
    // Initial, repeated, tilted both ways, beyond the limit, separation,
    // recontact, rest, lateral motion, forward motion and rest again.
    std::vector<rig::Row> rows;
    for (double angle : {0., 0., 0.025, -0.025, 0.1, -0.1})
        rows.push_back({0.001, z, angle, 4., 0., 0., 10., 0.8f});
    rows.push_back({0.001, radius + 0.05, -0.1, 4., 0., 0., 10., 0.8f});
    rows.push_back(rows.front());
    rows.push_back({0.001, z, 0., 0., 0., 0., 0., 0.8f});
    rows.push_back({0.001, z, 0., 0., 0.1, 0., 0., 0.8f});
    rows.push_back({0.001, z, 0., 4., 0., 0., 10., 0.8f});
    rows.push_back({0.001, z, 0., 0., 0., 0., 0., 0.8f});
    return rows;
}

static void regression(std::ostream& csv, const std::string& inputs, const std::string& tmp) {
    // FEDA has no speed correction here. An otherwise identical wheel in
    // a zero-gravity system must give the same finite wrench.
    rig::Flat track;
    std::shared_ptr<ChSystemNSC> normal_system, zero_system;
    auto normal = initialized(make(0), normal_system);
    auto zero = initialized(make(0), zero_system, 0);
    auto wrench = [&](const std::shared_ptr<ChTire>& tire, double vx) {
        auto spindle = tire->GetWheel()->GetSpindle();
        spindle->SetPos({0, 0, 0.4737});
        spindle->SetPosDt({vx, 0, 0});
        tire->SetStepsize(0.001);
        tire->Synchronize(0., track);
        tire->Advance(0.001);
        return tire->ReportTireForce(&track);
    };
    for (double vx : {0., 4.}) {
        const auto ref = wrench(normal, vx);
        const auto actual = wrench(zero, vx);
        check(actual.force.z() > 0, "zero gravity probe did not make contact");
        for (int i = 0; i < 3; ++i)
            check(close(actual.force[i], ref.force[i]) && close(actual.moment[i], ref.moment[i]),
                  "zero gravity produced a different or nonfinite wrench");
    }

    std::ifstream file(inputs + "/pac02-pressure.tir");
    const std::string source((std::istreambuf_iterator<char>(file)), {});
    const std::string json = inputs + "/pac02-pressure.json";
    SetVehicleDataPath(tmp + "/");
    auto from_tir = [&](const std::string& text) {
        std::ofstream(tmp + "/probe.tir") << text;
        rapidjson::Document doc;
        doc.Parse(R"({"Name":"probe","Type":"Tire","Template":"Pac02Tire","Mass":10,"Inertia":[1,1,1],
                       "Coefficient of Friction":0.8,"TIR Specification File":"probe.tir"})");
        return chrono_types::make_shared<Pac02Tire>(doc);
    };
    std::shared_ptr<ChSystemNSC> system;
    auto load = [&](const std::string& text) { return initialized(from_tir(text), system); };

    // Both table readers treat separators and comments alike, preserve a final
    // row without a line feed, and diagnose a malformed nonempty row.
    const std::string curve = "{pen fz}\n0 0\n0.025 5000\n0.05 10000";
    const auto tables = source + "[DEFLECTION_LOAD_CURVE]\n" + curve + "\n[BOTTOMING_CURVE]\n" + curve;
    auto plain = load(tables);
    auto spaced = load(replace(replace(tables, "0 0\n", "0 0\n \t\r\n"), "5000\n0.05", "5000$note\n\n0.05") +
                       "\n\t\r\n");
    check(close(plain->m_par.QFZ1, 20.) && close(plain->m_par.QFZ1, spaced->m_par.QFZ1) &&
              close(plain->m_par.QFZ2, spaced->m_par.QFZ2) && plain->m_bott_map.GetTable().size() == 3 &&
              plain->m_bott_map.GetTable() == spaced->m_bott_map.GetTable(),
          "blank curve rows changed fitted coefficients or interpolation points");
    for (const char* section : {"[DEFLECTION_LOAD_CURVE]", "[BOTTOMING_CURVE]"}) {
        try {
            load(source + section + "\n0 0\n1 2 garbage\n");
            check(false, "malformed curve not rejected");
        } catch (const std::invalid_argument& e) {
            check(std::string(e.what()).find(section) != std::string::npos, "missing curve diagnostic");
        }
    }

    const std::string pair = "IP = 300\nIP_NOM = 200";
    auto coefficients = [](const auto& p) {
        return std::array<double, 12>{p.PPX1, p.PPX2, p.PPX3, p.PPX4, p.PPY1, p.PPY2, p.PPY3, p.PPY4,
                                      p.QSY1, p.QSY2, p.QSY8, p.QPFZ1};
    };
    for (const char* keys : {"IP = 300", "IP_NOM = 200", ""}) {
        auto t = load(replace(source, pair, keys));
        check(!t->m_tire_conditions_found && coefficients(t->m_par) == std::array<double, 12>{},
              "incomplete pressure section did not clear pressure terms");
    }
    for (auto invalid : {replace(source, "IP = 300", "IP = 0"), replace(source, "IP = 300", "IP = -1"),
                         replace(source, "IP_NOM = 200", "IP_NOM = 0"), replace(source, "LIP = 1.25", "LIP = 0")}) {
        try {
            load(invalid);
            check(false, "invalid reference pressure accepted");
        } catch (const std::invalid_argument&) {
        }
    }
    for (const char* field : {"", "PDX3 = 0"}) {
        auto t = load(replace(source, "PDX3 = 25", field));
        check(t->m_par.PDX3 == 0, "missing or zero PDX3");
    }
    // Both readers replace an explicitly nonpositive rolling coefficient.
    for (const char* value : {"0", "-0.05", "0.03"}) {
        const double expected = std::stod(value) > 0 ? std::stod(value) : 0.01;
        check(close(load(replace(source, "QSY1 = 0.01", std::string("QSY1 = ") + value))->m_par.QSY1, expected),
              "TIR rolling resistance fallback");
        std::ifstream direct_file(json);
        const std::string text((std::istreambuf_iterator<char>(direct_file)), {});
        rapidjson::Document doc;
        doc.Parse(text.c_str());
        check(!doc.HasParseError(), "invalid JSON control");
        doc["Rolling Coefficients"]["QSY1"].SetDouble(std::stod(value));
        auto test = chrono_types::make_shared<Pac02Tire>(doc);
        check(close(test->m_par.QSY1, expected), "JSON rolling resistance fallback");
    }
    auto direct = chrono_types::make_shared<Pac02Tire>(json);
    const std::array<double, 12> expected = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.01, 0.002, 1., 0.5};
    for (auto t : {direct, load(source), load(replace(source, pair, "IP_NOM = 200\nIP = 300")),
                   load(replace(source, pair, "IP = 300$current\nIP_NOM = 200$reference"))}) {
        const auto& p = t->m_par;
        check(t->m_tire_conditions_found && p.IP == 300000 && p.IP_NOM == 200000 && coefficients(p) == expected,
              "pressure keys, conversion or coefficient retention");
        check(p.PDX1 == 1 && p.PDX2 == -0.05 && p.PDX3 == 25 && p.PEX1 == 0.1, "longitudinal dispatch");
    }

    auto t = load(source);
    auto spindle = t->GetWheel()->GetSpindle();
    for (auto row : pressure_rows(t->GetRadius())) {
        spindle->SetPos({0., 0., row.z});
        spindle->SetRot(QuatFromAngleX(row.camber));
        t->Synchronize(0., track);
        if (row.z > 0.5) {
            check(t->m_states.gamma == 0 && t->m_states.dpi == 0, "stale separated state");
            continue;
        }
        const double g = std::clamp(row.camber, -3 * CH_DEG_TO_RAD, 3 * CH_DEG_TO_RAD);
        const double load_now = (20 + 10 * g * g) * (t->GetDeflection() / 0.5) * 5000 * 1.1;
        check(close(t->m_states.gamma, g) && close(t->m_states.dpi, 0.2) && close(t->m_data.normal_force, load_now),
              "camber/pressure at first contact, repeated contact or recontact");
    }
    auto force = [&](int mode, double k, double a, double g) {
        t->m_use_mode = mode;
        std::array<double, 3> out;
        t->CalcFxyMz(out[0], out[1], out[2], k, a, 5000, g);
        return out;
    };
    for (double k : {0., -1.e-12, 1.e-12, 0.2}) {
        for (double a : {0., -1.e-12, 1.e-12, 0.1}) {
            const auto combined = force(4, k, a, 0);
            const auto raw = force(3, k, a, 0);
            for (int i = 0; i < 3; ++i)
                check(std::isfinite(combined[i]) && ((k && a) || close(combined[i], raw[i])), "pure slip limit");
        }
    }
    // Zeroing one peak collapses the opposite force in combined slip.
    // The same limit applies on a shifted axis with nonzero raw force.
    const auto original = t->m_par;
    for (double peak : {0., 1.e-12}) {
        t->m_par.PDY1 = peak;
        check(std::abs(force(4, 0.2, 0.1, 0)[0]) < 1.e-6 && std::abs(force(3, 0.2, 0.1, 0)[0]) > 1, "zero Dy");
        t->m_par = original;
        t->m_par.PDX1 = peak;
        t->m_par.PDX2 = 0;
        check(std::abs(force(4, 0.2, 0.1, 0)[1]) < 1.e-6 && std::abs(force(3, 0.2, 0.1, 0)[1]) > 1, "zero Dx");
        t->m_par = original;
    }
    // Set Kx = 5000, Ky = -5000, Svx = Svy = 625 for exact binary offsets.
    t->m_par.PKX1 = 1;
    t->m_par.PKY1 = -1;
    t->m_par.PPX1 = t->m_par.PPX2 = t->m_par.PPY1 = t->m_par.PPY2 = 0;
    t->m_par.PVX1 = t->m_par.PVY1 = 0.125;
    for (double delta : {0., -1.e-12, 1.e-12}) {
        check(std::abs(force(4, -0.125 + delta, 0.1, 0)[0]) < 1.e-6 && std::abs(force(3, -0.125, 0.1, 0)[0]) > 1,
              "shifted kappa axis");
        check(std::abs(force(4, 0.2, 0.125 + delta, 0)[1]) < 1.e-6 && std::abs(force(3, 0.2, 0.125, 0)[1]) > 1,
              "shifted alpha axis");
    }
    // Both numerator and denominator vanish for a zero stiffness on its
    // slip axis. The paired slip determines whether the offset survives.
    t->m_par.PKX1 = t->m_par.PKY1 = 0;
    for (double sign : {-1., 1.}) {
        const auto lateral = force(4, 0, sign * 0.1, 0);
        const auto longitudinal = force(4, sign * 0.2, 0, 0);
        check(close(lateral[0], 0) && close(lateral[1], 625), "lateral slip with offsets");
        check(close(longitudinal[0], 625) && close(longitudinal[1], 0), "longitudinal slip with offsets");
    }
    const auto origin = force(4, 0, 0, 0);
    check(close(origin[0], 625) && close(origin[1], 625), "pure limits with offsets");
    t->m_par = original;
    // At saturated slip X1 is clamped, so PDX3 scales the longitudinal
    // force directly. Compare two loads at identical slip and normal force.
    const auto straight = force(3, 1, 0, 0)[0];
    for (double g : {-0.04, 0.04})
        check(close(force(3, 1, 0, g)[0], straight * (1 - 25 * g * g)), "squared camber coefficient");
    check(close(t->CalcMy(0, 5000, 0), 37.5), "rolling resistance at elevated pressure");
    t->m_g = 0;
    t->m_par.QSY3 = 0.02;
    t->m_par.QSY4 = 0.003;
    t->m_states.vx = 4;
    check(close(t->CalcMy(0, 5000, 0), 37.5), "zero gravity lost static resistance");
    t->m_par.IP = 250000;
    t->Synchronize(0., track);
    check(close(t->m_data.normal_force, 5000) && close(t->CalcMy(0, 5000, 0), 31.25) &&
              !close(force(3, 1, 0, 0)[0], straight),
          "pressure control at scaled reference");

    const auto tir_rows = sweep(4, from_tir(source), pressure_rows);
    const auto json_rows = sweep(4, direct, pressure_rows);
    check(tir_rows == json_rows, "TIR and JSON pressure sweeps differ");
    csv << tir_rows;
}
}  // namespace pac02
