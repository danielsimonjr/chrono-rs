// Motor functions and slip of both DBP rigs, attached to a bare chassis body.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/cosim/ChVehicleCosimDBPRig.h"
using namespace chrono;
using namespace chrono::vehicle;
using A = ChVehicleCosimDBPRigImposedSlip::ActuationType;

static void check(bool condition) {
    if (!condition)
        throw std::runtime_error("drawbar regression failed");
}

static void check_invalid(A act, double base, double slip, double radius) {
    ChSystemSMC sys;
    auto chassis = chrono_types::make_shared<ChBody>();
    sys.AddBody(chassis);
    ChVehicleCosimDBPRigImposedSlip bad(act, base, slip);
    try {
        static_cast<ChVehicleCosimDBPRig&>(bad).Initialize(chassis, radius, 1e-3);
        throw std::runtime_error("invalid motor settings were accepted");
    } catch (const std::invalid_argument&) {
        check(sys.GetBodies().size() == 1 && sys.GetLinks().empty() && !bad.GetMotorFunction());
    }
    ChVehicleCosimDBPRigImposedSlip retry(A::SET_LIN_VEL, -1.5, -0.3);
    static_cast<ChVehicleCosimDBPRig&>(retry).Initialize(chassis, 0.5, 1e-3);
    check(sys.GetBodies().size() == 3 && sys.GetLinks().size() == 2 && std::isfinite(retry.GetSlip()));
}

static void check_filter_retry() {
    ChSystemSMC sys;
    auto chassis = chrono_types::make_shared<ChBody>();
    sys.AddBody(chassis);
    ChVehicleCosimDBPRigImposedSlip rig(A::SET_ANG_VEL, 2, 0.25);
    ChVehicleCosimDBPRig& b = rig;
    for (double window : {0.0004, 1e4}) {
        b.SetDBPFilterWindow(window);
        try {
            b.Initialize(chassis, 0.5, 1e-3);
            throw std::runtime_error("invalid filter window was accepted");
        } catch (const std::invalid_argument&) {
            check(sys.GetBodies().size() == 1 && sys.GetLinks().empty() && !b.GetMotorFunction());
        }
    }
    b.SetDBPFilterWindow(0.1);
    b.Initialize(chassis, 0.5, 1e-3);
    check(b.GetAngVel() == 2 && b.GetSlip() == 0.25);
}

static const double times[] = {-1, 0, 0.0999, 0.1, 0.1000001, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5,
                               0.6, 0.65, 0.7, 0.7000001, 0.75, 0.8, 1, 2};
void functions(bool legacy, int id, const std::shared_ptr<ChFunction>& f) {
    auto c = std::shared_ptr<ChFunction>(f->Clone());
    auto copy = std::unique_ptr<ChFunction>(c->Clone());
    check(c.get() != f.get() && copy.get() != c.get() && copy.get() != f.get());
    auto compare = [&](double t) {
        for (auto* clone : {c.get(), copy.get()})
            check(f->GetVal(t) == clone->GetVal(t) && f->GetDer(t) == clone->GetDer(t) && f->GetDer2(t) == clone->GetDer2(t));
    };
    if (!legacy) {
        for (double edge : {0.05, 0.05 + 0.1, 0.1, 0.1 + 0.3, 0.2, 0.2 + 0.5, 0.3, 0.3 + 0.6}) {
            compare(std::nextafter(edge, 0.));
            compare(edge);
            compare(std::nextafter(edge, 1.));
        }
    }
    for (double t : times) {
        if (!legacy) {
            compare(t);
            if (id == 0 && t == 0.45)
                check(c->GetVal(t) == 1 && c->GetDer(t) == 4);
        }
        std::printf("F,%d,%.17g,%.17g,%.17g,%.17g,%.17g\n", id, t, f->GetVal(t), f->GetDer(t), c->GetVal(t), c->GetDer(t));
    }
}

static void record_slip(bool legacy, int id, A act, double base, double slip, double radius) {
    ChSystemSMC sys;
    auto chassis = chrono_types::make_shared<ChBody>();
    chassis->SetPos(ChVector3d(1, 0, 0.5));
    sys.AddBody(chassis);
    ChVehicleCosimDBPRigImposedSlip rig(act, base, slip);
    if (id % 2)
        rig.SetRampingIntervals(0.1, 0.3);
    ChVehicleCosimDBPRig& b = rig;
    b.Initialize(chassis, radius, 1e-3);
    if (!legacy) {
        check(std::isfinite(b.GetAngVel()) && std::isfinite(b.GetLinVel()) && std::isfinite(b.GetSlip()));
        if (slip == 1)
            check(b.GetLinVel() == 0);
    }
    std::printf("S,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", id, (int)act, base, slip, radius, b.GetAngVel(), b.GetLinVel(), b.GetSlip(), b.GetTimeDelay());
    functions(legacy, id, b.GetMotorFunction());
}

int main(int argc, char** argv) {
    const bool legacy = argc == 2 && std::string(argv[1]) == "--legacy";
    int id = 0;
    for (A act : {A::SET_ANG_VEL, A::SET_LIN_VEL, A::UNKNOWN}) {
        for (double base : {2.0, -1.5, 0.0}) {
            for (double slip : {0.25, -0.3, 0.0}) {
                for (double radius : {0.4699, 0.0}) {
                    if (legacy || radius > 0)
                        record_slip(legacy, id, act, base, slip, radius);
                    ++id;
                }
            }
        }
    }
    if (!legacy) {
        check_filter_retry();
        const auto inf = std::numeric_limits<double>::infinity();
        const auto nan = std::numeric_limits<double>::quiet_NaN();
        const auto max = std::numeric_limits<double>::max();
        for (double ramp : {0.5, 2.0}) {
            ChSystemSMC sys;
            auto chassis = chrono_types::make_shared<ChBody>();
            sys.AddBody(chassis);
            ChVehicleCosimDBPRigImposedAngVel rig(max, 40);
            rig.SetRampingIntervals(0, ramp);
            auto& base = static_cast<ChVehicleCosimDBPRig&>(rig);
            try {
                base.Initialize(chassis, 0.5, 1e-3);
                throw std::runtime_error("overflowing angular ramp accepted");
            } catch (const std::invalid_argument&) {
                check(sys.GetBodies().size() == 1 && sys.GetLinks().empty() && !rig.GetMotorFunction());
            }
            rig.SetRampingIntervals(0, 0);
            base.Initialize(chassis, 0.5, 1e-3);
            check(rig.GetMotorFunction()->GetVal(1) == max && rig.GetMotorFunction()->GetDer(1) == 0);
        }
        for (A act : {A::SET_ANG_VEL, A::SET_LIN_VEL}) {
            for (double radius : {0., -1., inf, nan})
                check_invalid(act, 2, 0.25, radius);
            check_invalid(act, inf, 0.25, 0.5);
            check_invalid(act, 2, nan, 0.5);
            check_invalid(act, max, -0.25, 0.5);
            for (double slip : {std::nextafter(1., 0.), std::nextafter(1., 2.)})
                record_slip(false, id++, act, -2, slip, 0.5);
        }
        check_invalid(A::SET_LIN_VEL, 2, 1, 0.5);
        check_invalid(A::SET_LIN_VEL, 0, 1, 0.5);
        record_slip(false, id++, A::SET_ANG_VEL, 2, 1, 0.5);
    }
    for (const char* name : {"SET_LIN_VEL", "SET_ANG_VEL", "set_ang_vel", ""})
        std::printf("A,%s,%d,%s\n", name, (int)ChVehicleCosimDBPRigImposedSlip::GetActuationTypeFromString(name),
                    ChVehicleCosimDBPRigImposedSlip::GetActuationTypeAsString(ChVehicleCosimDBPRigImposedSlip::GetActuationTypeFromString(name)).c_str());
    // Default, early and late resistive force ramps.
    for (int k = 0; k < (legacy ? 2 : 3); k++) {
        ChSystemSMC sys;
        auto chassis = chrono_types::make_shared<ChBody>();
        chassis->SetMass(50);
        chassis->SetPos(ChVector3d(0, 0, 0.5));
        sys.AddBody(chassis);
        auto rig = chrono_types::make_shared<ChVehicleCosimDBPRigImposedAngVel>(3.0, 40.0);
        if (k == 1)
            rig->SetRampingIntervals(0.05, 0.1);
        if (k == 2)
            rig->SetRampingIntervals(0.3, 0.6);
        ChVehicleCosimDBPRig& b = *rig;
        b.Initialize(chassis, 0.5, 1e-3);
        functions(legacy, 100 + k, b.GetMotorFunction());
        for (int i = 0; i < 1000; i++) {
            sys.DoStepDynamics(1e-3);
            b.Advance(1e-3);
            if (!legacy) {
                const double delay = k == 0 ? 0.7 : k == 1 ? 0.15 : 0.9;
                check(std::abs(b.GetTimeDelay() - delay) < 1e-12);
                check(std::abs(b.GetDBP() - 40 * std::max(0., sys.GetChTime() - delay)) < 1e-11);
                if (k == 1 && i == 249)
                    check(std::abs(b.GetDBP() - 4) < 1e-11);
            }
            std::printf("G,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", 100 + k, i, sys.GetChTime(), b.GetLinVel(),
                        b.GetAngVel(), b.GetSlip(), b.GetFilteredSlip(), b.GetDBP(), b.GetFilteredDBP());
        }
    }
    return 0;
}
