#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-contact-objects.sh BUILD OUT (shared Chrono_core)
# The contact objects ChContactNSC, ChContactNSCrolling and ChContactSMC and the containers ChContactContainerNSC and
# ChContactContainerSMC on five bodies: 0 fixed with a stored speed, 1 free and turned, 2 a ChBodyAuxRef with an offset
# and turned reference frame, 3 asleep, 4 free. ChContactSMC.cpp is compiled here with the code of its Jacobians, which
# the source keeps in block comments; the same program with the library's own class writes the rows 5.
# A row holds its kind, its inputs and its results; the inputs of a contact are the bodies A and B, the points on A and
# B, the normal (3 each), the distance and the effective radius (13 numbers). Kinds:
#   0 NSC contact: contact, composite (11), stale, h, c, clamp, recovery, cache (1 or 0, then 3); then the rows n, the
#     plane N U V (9), the origin and quaternion of the coordinates (7), the Jacobians (12 n), force, torque, friction,
#     rolling, spinning, the right-hand sides after Reset (n), Qc over 0.25 (n), the compliance terms (n), the residual
#     over 0.5 (18), the gathered reactions (n), the cache (3), the right-hand sides of ConstraintsBiLoad_C (n), the
#     fetched force and torque. With stale = 1 the object was a compliant contact before Reset.
#   1 SMC contact: contact, composite (13), force model, material properties, adhesion model, tangential model, h, dx, dw
#     (12 each); then the penetration, force, torque, absolute force and torque, the residual over 0.5 (18), CalculateQ at
#     x + dx and w + dw (12), the same with center-of-mass points and correct speeds (12), K and R of the class (144
#     each), K and R from the second Q (144 each), the block for 0.3 K + 0.7 R (144)
#   2 material of a body: method, body, values (11 or 15)
#   3 AddContact: method, contact, own (0 or 1), pass, two materials (22 or 30); then GetNumContacts and
#     GetNumConstraintsUnilateral
#   4 report: method, stop, pass; then the contacts seen, and for each the bodies, the points, the plane (9), distance,
#     radius, force, torque and offset
#   6 whole container: method, pass, h, c; then the results of its hooks
#   7 forces: method, pass, then force and torque of each body (30)
#   5 stiff contact of the library: 1 when GetJacobianK, GetJacobianR and GetJacobianKRM are null
#   8 step: scene, step, h, then position, quaternion, velocity, angular velocity of bodies 1 and 2 (26), the number of
#     contacts and their force and torque (6 each)
#   9 one stiff step: h, velocity, angular velocity, then velocity and angular velocity after the step
# SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# The comment marks alone on a line after CreateJacobians enclose the code of the three Jacobian functions. That code takes
# a new ChStateDelta to be zero, but its constructor leaves the values uninitialized (ChState.h:128), so zero the two
# perturbations.
sed '/ChContactSMC::CreateJacobians/,$ { /^    \/\*$/d; /^    \*\/$/d }; s/ChStateDelta \(prtrb[AB]\)(.*;$/& \1.setConstant(0);/' "$root/src/chrono/physics/ChContactSMC.cpp" \
    > "$tmp/ChContactSMC.cpp"
cat > "$tmp/objects.cpp" <<'CPP'
#include <cstring>
#include <iomanip>
#include <iostream>
#include <list>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChConstraintTuple.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
using namespace chrono;
using V = ChVector3d;
using Vec = ChVectorDynamic<>;

struct Row {
    explicit Row(int kind) { std::cout << kind; }
    ~Row() { std::cout << '\n'; }
    Row& operator<<(double x) { std::cout << ',' << x; return *this; }
    Row& operator<<(const V& v) { return *this << v.x() << v.y() << v.z(); }
    Row& operator<<(const ChQuaterniond& q) { return *this << q.e0() << q.e1() << q.e2() << q.e3(); }
    Row& operator<<(const ChMatrix33<>& m) { return *this << m.GetAxisX() << m.GetAxisY() << m.GetAxisZ(); }
    template <class T>
    Row& vector(const T& v) { for (int i = 0; i < v.size(); ++i) *this << double(v[i]); return *this; }
    Row& matrix(const ChMatrixDynamic<>& m) {
        for (int i = 0; i < m.rows(); ++i) for (int j = 0; j < m.cols(); ++j) *this << m(i, j);
        return *this;
    }
};

struct Setup { V pos; double angle; V axis; V vel; V omega; double mass; };
const Setup setups[5] = {
    {V(0.4, -1.1, 0.2), 0.7, V(1, 2, -1), V(0.3, 0, -0.1), V(0, 0.2, 0.4), 5},
    {V(-0.6, 0.9, 1.3), 2.1, V(-2, 1, 3), V(1.5, -0.7, 0.2), V(0.8, -1.9, 2.6), 2.5},
    {V(0.1, 0.2, -0.3), -1.3, V(0, 1, 1), V(-0.4, 0.6, 0.9), V(-3.1, 0.5, 1.2), 0.75},
    {V(2, -3, 4), 0.4, V(1, 0, 0), V(0, 0, 0), V(0, 0, 0), 1},
    {V(0, 0, 0), 0, V(0, 0, 1), V(0, 1, 0), V(1, 0, 0), 3}};

template <class S>
struct World : S {
    std::vector<std::shared_ptr<ChBody>> list;
    void SetH(double h) { this->step = h; }
    template <class M>
    void Build(const std::vector<std::shared_ptr<M>>& materials) {
        this->SetSleepingAllowed(true);
        for (int k = 0; k < 5; ++k) {
            const Setup& s = setups[k];
            const auto q = QuatFromAngleAxis(s.angle, s.axis.GetNormalized());
            std::shared_ptr<ChBody> b;
            if (k == 2) b = chrono_types::make_shared<ChBodyAuxRef>(); else b = chrono_types::make_shared<ChBody>();
            b->SetMass(s.mass);
            b->SetPos(s.pos);
            b->SetRot(q);
            if (k == 0) b->SetFixed(true);
            if (k == 2) {
                auto aux = std::static_pointer_cast<ChBodyAuxRef>(b);
                const ChFrame<> com_to_ref(V(0.2, -0.1, 0.35), QuatFromAngleAxis(0.6, V(1, -1, 2).GetNormalized()));
                aux->SetFrameCOMToRef(com_to_ref);
                aux->SetFrameRefToAbs(ChFrame<>(s.pos, q) * com_to_ref.GetInverse());
            }
            b->SetPosDt(s.vel);
            b->SetAngVelLocal(s.omega);
            if (!materials.empty())
                b->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(materials[k], 0.1));
            this->AddBody(b);
            list.push_back(b);
        }
        list[3]->SetSleeping(true);
        this->Setup();
        this->Update(0.0, UpdateFlags::UPDATE_ALL);
        // The descriptor numbers the variables of the bodies in their order.
        this->GetSystemDescriptor()->BeginInsertion();
        this->InjectVariables(*this->GetSystemDescriptor());
        this->GetSystemDescriptor()->EndInsertion();
    }
};

struct Contact { int a, b; V pa, pb, n; double dist, radius; };
Row& operator<<(Row& r, const Contact& c) {
    return r << c.a << c.b << c.pa << c.pb << c.n << c.dist << c.radius;
}
Contact make(int a, int b, V p, V n, double dist, double radius) {
    n.Normalize();
    return {a, b, p, p + n * dist, n, dist, radius};
}
const std::vector<Contact> hits = {
    make(0, 1, V(0.1, 0.2, 0.7), V(0, 0, 1), -0.004, 0.2), make(1, 2, V(-0.3, 0.5, 0.4), V(0.6, -0.3, 0.2), -0.01, 0.35),
    make(2, 4, V(0.2, 0.1, -0.1), V(0, 1, 0), 0.003, 0.1), make(4, 1, V(-0.4, 0.4, 0.6), V(1, 1, -2), -0.002, 0.5),
    make(3, 0, V(1, -2, 2), V(-1, 0.5, 0), -0.02, 0.3), make(3, 2, V(1, -1.4, 2), V(0.2, 0.8, -1), -0.003, 0.15),
    make(0, 4, V(0.2, -0.5, 0.1), V(-0.7, 0.7, 0.1), -0.05, 0.25)};

ChCollisionInfo info(const std::vector<std::shared_ptr<ChBody>>& list, const Contact& c, float* cache = nullptr) {
    ChCollisionInfo i;
    auto model = [](ChBody& b) { return b.GetCollisionModel().get(); };
    if (auto* m = model(*list[c.a])) { i.modelA = m; i.shapeA = m->GetShapeInstance(0).shape.get(); }
    if (auto* m = model(*list[c.b])) { i.modelB = m; i.shapeB = m->GetShapeInstance(0).shape.get(); }
    i.vpA = c.pa; i.vpB = c.pb; i.vN = c.n; i.distance = c.dist; i.eff_radius = c.radius; i.reaction_cache = cache;
    return i;
}

using Nsc11 = std::array<float, 11>;
ChContactMaterialCompositeNSC composite(const Nsc11& v) {
    ChContactMaterialCompositeNSC m;
    m.static_friction = v[0]; m.sliding_friction = v[1]; m.rolling_friction = v[2]; m.spinning_friction = v[3];
    m.restitution = v[4]; m.cohesion = v[5]; m.dampingf = v[6]; m.compliance = v[7]; m.complianceT = v[8];
    m.complianceRoll = v[9]; m.complianceSpin = v[10];
    return m;
}

std::vector<ChConstraintTwoTuples*> rows(ChContactNSC& c) {
    std::vector<ChConstraint*> list{c.GetConstraintNx(), c.GetConstraintTu(), c.GetConstraintTv()};
    if (auto* roll = dynamic_cast<ChContactNSCrolling*>(&c))
        for (ChConstraint* r : {(ChConstraint*)roll->GetConstraintRx(), (ChConstraint*)roll->GetConstraintRu(),
                                (ChConstraint*)roll->GetConstraintRv()}) list.push_back(r);
    std::vector<ChConstraintTwoTuples*> out;
    for (auto* r : list) out.push_back(dynamic_cast<ChConstraintTwoTuples*>(r));
    return out;
}

Vec pattern(int n, double scale) {
    Vec v(n);
    for (int i = 0; i < n; ++i) v(i) = scale * (0.7 * (i + 1) - 2);
    return v;
}

void nsc(World<ChSystemNSC>& sys, const Contact& hit, const Nsc11& values, bool stale, double h, double c, bool clamp,
         double recovery, bool cached) {
    sys.SetH(h);
    auto* container = sys.GetContactContainer().get();
    ChBody *a = sys.list[hit.a].get(), *b = sys.list[hit.b].get();
    float cache[3] = {1.5f, -0.25f, 0.75f};
    const auto mat = composite(values);
    const auto cinfo = info(sys.list, hit, cached ? cache : nullptr);
    const bool rolling = values[2] > 0 || values[3] > 0;
    const double bounce = 0.15;
    const Nsc11 soft = {0.3f, 0.3f, 0.02f, 0.01f, 0, 0, 0.01f, 2e-4f, 3e-4f, 5e-4f, 7e-4f};
    const auto first = stale ? composite(soft) : mat;
    std::unique_ptr<ChContactNSC> contact;
    if (rolling) contact = std::make_unique<ChContactNSCrolling>(container, a, b, cinfo, first, bounce);
    else contact = std::make_unique<ChContactNSC>(container, a, b, cinfo, first, bounce);
    const int n = rolling ? 6 : 3;
    if (stale) {
        // A step of the compliant contact: a small closing speed and no restitution, so it settles.
        Vec qc = Vec::Zero(n);
        contact->ContIntLoadConstraint_C(0, qc, c, clamp, recovery);
        contact->ContIntToDescriptor(0, pattern(n, 1), qc);
        if (rolling) static_cast<ChContactNSCrolling&>(*contact).Reset(a, b, cinfo, mat, bounce);
        else contact->Reset(a, b, cinfo, mat, bounce);
    }
    auto list = rows(*contact);
    Row row(0);
    row << hit; row.vector(values) << stale << h << c << clamp << recovery << cached << cache[0] << cache[1] << cache[2];
    const auto coords = contact->GetContactCoords();
    row << n << contact->GetContactPlane() << coords.pos << coords.rot;
    for (auto* r : list)
        for (auto* t : {r->TupleA(), r->TupleB()}) row.vector(static_cast<ChConstraintTuple_1vars<6>*>(t)->Cq1());
    row << contact->GetContactForce() << VNULL << contact->GetFriction();
    if (rolling) {
        auto* roll = static_cast<ChContactNSCrolling*>(contact.get());
        row << roll->GetRollingFriction() << roll->GetSpinningFriction();
    } else row << 0 << 0;
    for (auto* r : list) row << r->GetRightHandSide();
    Vec qc = Vec::Constant(n + 2, 0.25);
    contact->ContIntLoadConstraint_C(1, qc, c, clamp, recovery);
    row.vector(Vec(qc.segment(1, n)));
    for (auto* r : list) row << r->GetComplianceTerm();
    Vec R = Vec::Constant(18, 0.5);
    contact->ContIntLoadResidual_CqL(1, R, pattern(n + 1, 3), 1.5);
    row.vector(R);
    contact->ContIntStateScatterReactions(1, pattern(n + 1, 2));
    Vec L = Vec::Zero(n);
    contact->ContIntStateGatherReactions(0, L);
    row.vector(L) << cache[0] << cache[1] << cache[2];
    contact->ConstraintsBiReset();
    contact->ConstraintsBiLoad_C(c, recovery, clamp);
    for (auto* r : list) row << r->GetRightHandSide();
    contact->ContIntToDescriptor(1, pattern(n + 1, 5), qc);
    contact->ConstraintsFetch_react(2.5);
    contact->ContIntFromDescriptor(0, L);
    if ((L - pattern(n + 1, 5).segment(1, n)).norm() != 0) throw std::runtime_error("round trip");
    // ChContactNSCrolling::GetContactTorque is not const, so it does not override the query of ChContact, which gives zero.
    row << contact->GetContactForce();
    if (rolling) row << static_cast<ChContactNSCrolling*>(contact.get())->GetContactTorque(); else row << VNULL;
}

using Smc13 = std::array<float, 13>;
ChContactMaterialCompositeSMC composite(const Smc13& v) {
    ChContactMaterialCompositeSMC m;
    m.E_eff = v[0]; m.G_eff = v[1]; m.mu_eff = v[2]; m.muRoll_eff = v[3]; m.muSpin_eff = v[4]; m.cr_eff = v[5];
    m.adhesion_eff = v[6]; m.adhesionMultDMT_eff = v[7]; m.adhesionSPerko_eff = v[8];
    m.kn = v[9]; m.kt = v[10]; m.gn = v[11]; m.gt = v[12];
    return m;
}

struct States { ChState xa{7, nullptr}, xb{7, nullptr}; ChStateDelta wa{6, nullptr}, wb{6, nullptr}; };

// CalculateQ with the contact points in the frame of the center of mass and the speeds of ChFrameMoving.
Vec right_q(ChContactSMC& c, ChContactable& a, ChContactable& b, const V& pa, const V& pb, const V& n, const States& s,
            const ChContactMaterialCompositeSMC& mat) {
    ChBody* body[2] = {static_cast<ChBody*>(&a), static_cast<ChBody*>(&b)};
    const ChState* x[2] = {&s.xa, &s.xb};
    const ChStateDelta* w[2] = {&s.wa, &s.wb};
    V p[2] = {pa, pb}, v[2];
    for (int i = 0; i < 2; ++i) {
        const V local = body[i]->GetFrameCOMToAbs().TransformPointParentToLocal(p[i]);
        ChFrameMoving<> f(ChCoordsysd(x[i]->segment(0, 7)));
        f.SetPosDt(V(w[i]->segment(0, 3)));
        f.SetAngVelLocal(V(w[i]->segment(3, 3)));
        p[i] = f.TransformPointLocalToParent(local);
        v[i] = f.PointSpeedLocalToParent(local);
    }
    const V dir = (p[0] - p[1]).GetNormalized();
    double delta = (p[0] - p[1]).Length();
    if (Vdot(dir, n) < 0) delta = -delta;
    const auto wrench = c.CalculateForceTorque(delta, dir, v[0], v[1], mat);
    Vec q(12);
    a.ContactComputeQ(-wrench.force, -wrench.torque, p[0], *x[0], q, 0);
    b.ContactComputeQ(wrench.force, wrench.torque, p[1], *x[1], q, 6);
    return q;
}

void configure(ChSystemSMC& sys, int model, bool props, int adhesion, int tangential) {
    sys.SetContactForceModel(ChSystemSMC::ContactForceModel(model));
    sys.UseMaterialProperties(props);
    sys.SetAdhesionForceModel(ChSystemSMC::AdhesionForceModel(adhesion));
    sys.SetTangentialDisplacementModel(ChSystemSMC::TangentialDisplacementModel(tangential));
}

void smc(World<ChSystemSMC>& sys, const Contact& hit, const Smc13& values, int model, bool props, int adhesion,
         int tangential, double h) {
    sys.SetH(h);
    configure(sys, model, props, adhesion, tangential);
    sys.SetContactStiff(true);
    ChContactable &a = *sys.list[hit.a], &b = *sys.list[hit.b];
    const auto mat = composite(values);
    ChContactSMC c(sys.GetContactContainer().get(), &a, &b, info(sys.list, hit), mat);
    Row row(1);
    row << hit; row.vector(values) << model << props << adhesion << tangential << h;
    const Vec dx = pattern(12, 3e-4), dw = pattern(12, 0.05);
    row.vector(dx).vector(dw) << c.GetContactPenetration() << c.GetContactForce() << c.GetContactTorque()
        << c.GetContactForceAbs() << c.GetContactTorqueAbs();
    Vec R = Vec::Constant(18, 0.5);
    c.ContIntLoadResidual_F(R, 1.5);
    row.vector(R);
    States s;
    a.ContactableGetStateBlockPosLevel(s.xa); a.ContactableGetStateBlockVelLevel(s.wa);
    b.ContactableGetStateBlockPosLevel(s.xb); b.ContactableGetStateBlockVelLevel(s.wb);
    auto moved = [&](const Vec& ddx, const Vec& ddw) {
        States t = s;
        ChStateDelta da(6, nullptr), db(6, nullptr);
        da.segment(0, 6) = ddx.segment(0, 6); db.segment(0, 6) = ddx.segment(6, 6);
        a.ContactableIncrementState(s.xa, da, t.xa);
        b.ContactableIncrementState(s.xb, db, t.xb);
        t.wa.segment(0, 6) += ddw.segment(0, 6); t.wb.segment(0, 6) += ddw.segment(6, 6);
        return t;
    };
    const States at = moved(dx, dw);
    Vec q(12);
    c.CalculateQ(at.xa, at.wa, at.xb, at.wb, mat, q);
    row.vector(q).vector(right_q(c, a, b, hit.pa, hit.pb, hit.n, at, mat));
    row.matrix(*c.GetJacobianK()).matrix(*c.GetJacobianR());
    ChMatrixDynamic<> K(12, 12), J(12, 12);
    const Vec zero = Vec::Zero(12), q0 = right_q(c, a, b, hit.pa, hit.pb, hit.n, s, mat);
    for (int i = 0; i < 12; ++i) {
        Vec d = zero;
        d(i) = 1e-5;
        K.col(i) = (right_q(c, a, b, hit.pa, hit.pb, hit.n, moved(d, zero), mat) - q0) * (-1 / 1e-5);
        J.col(i) = (right_q(c, a, b, hit.pa, hit.pb, hit.n, moved(zero, d), mat) - q0) * (-1 / 1e-5);
    }
    row.matrix(K).matrix(J);
    c.ContKRMmatricesLoad(0.3, 0.7);
    row.matrix(const_cast<ChKRMBlock*>(c.GetJacobianKRM())->GetMatrix());
}

using Record = std::vector<float>;
std::shared_ptr<ChContactMaterialNSC> surface(ChContactMaterialNSC*, const Record& v) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetStaticFriction(v[0]); m->SetSlidingFriction(v[1]); m->SetRollingFriction(v[2]); m->SetSpinningFriction(v[3]);
    m->SetRestitution(v[4]); m->SetCohesion(v[5]); m->SetDampingF(v[6]); m->SetCompliance(v[7]);
    m->SetComplianceT(v[8]); m->SetComplianceRolling(v[9]); m->SetComplianceSpinning(v[10]);
    return m;
}
std::shared_ptr<ChContactMaterialSMC> surface(ChContactMaterialSMC*, const Record& v) {
    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
    m->SetStaticFriction(v[0]); m->SetSlidingFriction(v[1]); m->SetRollingFriction(v[2]); m->SetSpinningFriction(v[3]);
    m->SetRestitution(v[4]); m->SetYoungModulus(v[5]); m->SetPoissonRatio(v[6]); m->SetAdhesion(v[7]);
    m->SetAdhesionMultDMT(v[8]); m->SetAdhesionSPerko(v[9]); m->SetKn(v[10]); m->SetKt(v[11]); m->SetGn(v[12]);
    m->SetGt(v[13]);
    return m;
}

// Friction up by a quarter on every contact of body 1; rolling friction and compliance on those of body 4.
struct Change : ChContactContainer::AddContactCallback {
    void OnAddContact(const ChCollisionInfo& c, ChContactMaterialComposite* const material) override {
        auto has = [&](int id) {
            return c.modelA->GetContactable()->GetPhysicsItem()->GetTag() == id ||
                   c.modelB->GetContactable()->GetPhysicsItem()->GetTag() == id;
        };
        if (auto* m = dynamic_cast<ChContactMaterialCompositeNSC*>(material)) {
            if (has(1)) m->static_friction *= 1.25f;
            if (has(4)) { m->rolling_friction = 0.0625f; m->compliance = 1e-4f; }
        }
        if (auto* m = dynamic_cast<ChContactMaterialCompositeSMC*>(material)) {
            if (has(1)) m->mu_eff *= 1.25f;
            if (has(4)) m->cr_eff = 0.125f;
        }
    }
};

struct Report : ChContactContainer::ReportContactCallback {
    int stop, seen = 0;
    std::ostringstream text;
    explicit Report(int n) : stop(n) { text << std::setprecision(17); }
    void add(const V& v) { text << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
    bool OnReportContact(const V& pa, const V& pb, const ChMatrix33<>& plane, double distance, double radius,
                         const V& force, const V& torque, ChContactable* a, ChContactable* b, int offset) override {
        text << ',' << a->GetPhysicsItem()->GetTag() << ',' << b->GetPhysicsItem()->GetTag();
        for (const V& v : {pa, pb, plane.GetAxisX(), plane.GetAxisY(), plane.GetAxisZ()}) add(v);
        text << ',' << distance << ',' << radius;
        add(force); add(torque);
        text << ',' << offset;
        return ++seen != stop;
    }
};

template <class S, class M, class C>
void container(int method, const std::vector<Record>& records, const std::vector<Record>& own) {
    World<S> sys;
    std::vector<std::shared_ptr<M>> materials;
    for (int k = 0; k < 5; ++k) {
        materials.push_back(surface((M*)nullptr, records[k % records.size()]));
        (Row(2) << method << k).vector(records[k % records.size()]);
    }
    if constexpr (std::is_same_v<S, ChSystemNSC>) sys.SetMinBounceSpeed(0.15);
    sys.Build(materials);
    for (int k = 0; k < 5; ++k) sys.list[k]->SetTag(k);
    const double h = 0.01, c = 100;
    sys.SetH(h);
    auto& box = static_cast<C&>(*sys.GetContactContainer());
    // Pass 0 fills an empty container, pass 1 reuses it with fewer contacts of other kinds, pass 2 has the callback.
    for (int pass = 0; pass < 3; ++pass) {
        if (pass == 2) box.RegisterAddContactCallback(chrono_types::make_shared<Change>());
        box.BeginAddContact();
        for (int k = 0; k < int(hits.size()); ++k) {
            if (pass == 1 && k % 3 == 1) continue;
            const Contact& hit = hits[pass == 1 ? hits.size() - 1 - k : k];
            const bool with = (k + pass) % 3 == 0;
            const Record &m1 = own[(k + pass) % own.size()], &m2 = own[(k + 1) % own.size()];
            if (with) box.AddContact(info(sys.list, hit), surface((M*)nullptr, m1), surface((M*)nullptr, m2));
            else box.AddContact(info(sys.list, hit));
            Row row(3);
            row << method << hit << with << pass;
            row.vector(m1).vector(m2) << box.GetNumContacts() << box.GetNumConstraintsUnilateral();
        }
        box.EndAddContact();
        const int n = box.GetNumConstraintsUnilateral();
        auto& descriptor = *sys.GetSystemDescriptor();
        {
        Row all(6);
        all << method << pass << h << c;
        Vec R = Vec::Constant(18, 0.5);
        if constexpr (std::is_same_v<S, ChSystemNSC>) {
            Vec qc = Vec::Constant(n + 1, 0.25);
            box.IntLoadConstraint_C(1, qc, c, c, true, 0.2);
            all.vector(qc);
            box.IntLoadResidual_CqL(1, R, pattern(n + 1, 0.3), 1.5);
            all.vector(R);
            box.ConstraintsBiReset();
            box.ConstraintsBiLoad_C(c, 0.2, true);
            box.InjectConstraints(descriptor);
            descriptor.UpdateCountsAndOffsets();
            for (auto* r : descriptor.GetConstraints()) all << r->GetRightHandSide() << r->GetComplianceTerm();
            ChStateDelta v(18, nullptr);
            box.IntToDescriptor(0, v, R, 1, pattern(n + 1, 0.4), qc);
            Vec l = Vec::Zero(n);
            box.IntFromDescriptor(0, v, 0, l);
            all.vector(l);
            box.ConstraintsFetch_react(2.5);
            box.IntStateGatherReactions(0, l);
            all.vector(l);
            box.IntStateScatterReactions(1, pattern(n + 1, 0.6));
        } else {
            box.IntLoadResidual_F(0, R, 1.5);
            all.vector(R);
        }
        }
        for (int stop : {0, 1, 2, 4}) {
            auto report = chrono_types::make_shared<Report>(stop);
            box.ReportAllContacts(report);
            Row row(4);
            row << method << stop << pass << report->seen;
            std::cout << report->text.str();
        }
        descriptor.BeginInsertion();
        sys.InjectVariables(descriptor);
        descriptor.EndInsertion();
        box.ComputeContactForces();
        Row forces(7);
        forces << method << pass;
        for (auto& b : sys.list) forces << box.GetContactableForce(b.get()) << box.GetContactableTorque(b.get());
    }
    box.RemoveAllContacts();
    if (box.GetNumContacts() != 0) throw std::runtime_error("remove");
}

// Two balls on the floor z = 0 with analytic contacts, body 1 with its own materials and body 2 with those of the bodies
// and the callback.
template <class M>
struct Floor : ChSystem::CustomCollisionCallback {
    std::vector<std::shared_ptr<ChBody>> list;
    std::shared_ptr<M> own;
    void OnCustomCollision(ChSystem* sys) override {
        for (int k = 1; k < 3; ++k) {
            const V p = list[k]->GetPos();
            const double gap = p.z() - 0.25;
            if (gap > 0.01) continue;
            const auto cinfo = info(list, {0, k, V(p.x(), p.y(), 0), V(p.x(), p.y(), gap), V(0, 0, 1), gap, 0.25});
            if (k == 1) sys->GetContactContainer()->AddContact(cinfo, own, own);
            else sys->GetContactContainer()->AddContact(cinfo);
        }
    }
};
struct Step : ChContactContainer::AddContactCallback {
    void OnAddContact(const ChCollisionInfo& c, ChContactMaterialComposite* const material) override {
        if (auto* m = dynamic_cast<ChContactMaterialCompositeNSC*>(material)) {
            m->static_friction = 0.5f; m->spinning_friction = 0.03125f; m->rolling_friction = 0.0078125f;
        }
        if (auto* m = dynamic_cast<ChContactMaterialCompositeSMC*>(material)) { m->mu_eff = 0.5f; m->cr_eff = 0.25f; }
    }
};

template <class S, class M>
void steps(int scene, const Record& body, const Record& own, double h) {
    S sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    if constexpr (std::is_same_v<S, ChSystemNSC>) sys.SetMinBounceSpeed(0.15);
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    auto floor = chrono_types::make_shared<Floor<M>>();
    floor->own = surface((M*)nullptr, own);
    for (int k = 0; k < 3; ++k) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(1.5);
        b->SetInertiaXX(V(0.04, 0.05, 0.06));
        b->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(surface((M*)nullptr, body), 0.25));
        if (k == 0) b->SetFixed(true);
        if (k > 0) {
            b->SetPos(V(k, 0, k == 1 ? 0.3 : 0.2499));
            b->SetPosDt(V(0.5, 0.2 * k, k == 1 ? -1 : 0));
            b->SetAngVelLocal(V(1, -2, 3));
        }
        sys.AddBody(b);
        floor->list.push_back(b);
    }
    sys.RegisterCustomCollisionCallback(floor);
    sys.GetContactContainer()->RegisterAddContactCallback(chrono_types::make_shared<Step>());
    for (int i = 0; i < 80; ++i) {
        if (!sys.DoStepDynamics(h)) throw std::runtime_error("step");
        Row row(8);
        row << scene << i << h;
        for (int k = 1; k < 3; ++k) {
            const auto& b = *floor->list[k];
            row << b.GetPos() << b.GetRot() << b.GetPosDt() << b.GetAngVelParent();
        }
        for (int k = 0; k < 3; ++k) floor->list[k]->SetTag(k);
        auto report = chrono_types::make_shared<Report>(0);
        sys.GetContactContainer()->ReportAllContacts(report);
        row << report->seen;
        std::cout << report->text.str();
    }
}

// A body whose point speeds at a given state are those of ChFrameMoving: ChBody.cpp:721-730 leaves the arm of the point
// in body axes, which changes the derivatives with respect to the rotation of a spinning body.
struct RightBody : ChBody {
    ChVector3d GetContactPointSpeed(const V& p) override { return PointSpeedLocalToParent(TransformPointParentToLocal(p)); }
    ChVector3d GetContactPointSpeed(const V& local, const ChState& x, const ChStateDelta& w) override {
        ChFrameMoving<> f(ChCoordsysd(x.segment(0, 7)));
        f.SetPosDt(V(w.segment(0, 3)));
        f.SetAngVelLocal(V(w.segment(3, 3)));
        return f.PointSpeedLocalToParent(local);
    }
};

// One linearized implicit step of two balls with a stiff contact.
void stiff(const Record& material, const V& v, const V& w, double h) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    sys.SetContactStiff(true);
    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    auto floor = chrono_types::make_shared<Floor<ChContactMaterialSMC>>();
    floor->own = surface((ChContactMaterialSMC*)nullptr, material);
    for (int k = 0; k < 3; ++k) {
        auto b = chrono_types::make_shared<RightBody>();
        b->SetMass(1.5);
        b->SetInertiaXX(V(0.04, 0.05, 0.06));
        b->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(floor->own, 0.25));
        b->SetFixed(k == 0);
        if (k > 0) {
            b->SetPos(V(3 * k, 0, 0.2475));
            b->SetPosDt(v * k);
            b->SetAngVelLocal(w);
        }
        sys.AddBody(b);
        floor->list.push_back(b);
    }
    sys.RegisterCustomCollisionCallback(floor);
    if (!sys.DoStepDynamics(h)) throw std::runtime_error("stiff step");
    Row row(9);
    row.vector(material) << h << v << w;
    for (int k = 1; k < 3; ++k) row << floor->list[k]->GetPosDt() << floor->list[k]->GetAngVelLocal();
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const Record smooth = {0.4f, 0.3f, 0, 0, 0.5f, 1e6f, 0.3f, 0.5f, 2, 1, 3e5f, 1e5f, 50, 30};
    const Smc13 pair = {5e5f, 2e5f, 0.4f, 0, 0, 0.5f, 0.75f, 3, 1, 3e5f, 1e5f, 50, 30};
    World<ChSystemSMC> soft;
    soft.Build(std::vector<std::shared_ptr<ChContactMaterialSMC>>());
    if (argc > 1) {
        soft.SetContactStiff(true);
        soft.SetH(0.001);
        ChContactSMC c(soft.GetContactContainer().get(), soft.list[0].get(), soft.list[1].get(), info(soft.list, hits[0]),
                       composite(pair));
        Row(5) << (!c.GetJacobianK() && !c.GetJacobianR() && !c.GetJacobianKRM());
        return 0;
    }
    World<ChSystemNSC> rigid;
    rigid.Build(std::vector<std::shared_ptr<ChContactMaterialNSC>>());
    const std::vector<Nsc11> pairs = {
        {0.6f, 0.5f, 0, 0, 0, 0, 0, 0, 0, 0, 0},                                  // rigid
        {0.3f, 0.3f, 0.02f, 0, 0.9f, 0, 0, 0, 0, 0, 0},                           // rolling, bouncing
        {0.3f, 0.3f, 0, 0.01f, 0.1f, 2, 0.02f, 0, 0, 5e-4f, 7e-4f},               // spinning, cohesive
        {0.4f, 0.4f, 0, 0, 0.9f, 1, 0.01f, 1e-4f, 2e-4f, 0, 0},                   // compliant, bouncing
        {0.4f, 0.4f, 0.03f, 0.02f, 0, 0, 0.01f, 1e-4f, 2e-4f, 3e-4f, 4e-4f}};     // compliant, rolling
    const double h = 0.01;
    for (const auto& hit : hits)
        for (const auto& mat : pairs)
            for (int clamp = 0; clamp < 2; ++clamp)
                nsc(rigid, hit, mat, false, h, clamp ? 100 : 80, clamp, 0.3, clamp);
    for (int k = 0; k < 4; ++k)
        for (int stale = 0; stale < 2; ++stale) nsc(rigid, hits[k], pairs[k], stale, h, 100, true, 0.3, false);
    int k = 0;
    for (int model = 0; model < 4; ++model)
        for (int props = 0; props < 2; ++props)
            for (int adhesion = 0; adhesion < 3; ++adhesion, ++k) {
                const Contact& hit = hits[std::vector<int>{0, 1, 3, 5, 6}[k % 5]];
                smc(soft, hit, pair, model, props, adhesion, k % 2, 0.001);
            }
    const Record hard = {0.6f, 0.6f, 0, 0, 0, 0, 0, 0, 0, 0, 0}, rolls = {0.5f, 0.5f, 0.03f, 0.02f, 0.7f, 0, 0.01f, 0, 0, 1e-4f, 2e-4f},
                 bends = {0.4f, 0.4f, 0.05f, 0, 0.2f, 1.5f, 0.02f, 1e-4f, 3e-4f, 0, 0};
    container<ChSystemNSC, ChContactMaterialNSC, ChContactContainerNSC>(0, {hard, rolls, bends}, {rolls, hard, bends, rolls});
    const Record other = {0.2f, 0.2f, 0, 0, 0.8f, 4e5f, 0.2f, 0, 0, 0, 2e5f, 2e5f, 40, 20};
    container<ChSystemSMC, ChContactMaterialSMC, ChContactContainerSMC>(1, {smooth, other}, {other, smooth, smooth});
    steps<ChSystemNSC, ChContactMaterialNSC>(0, hard, rolls, 0.005);
    steps<ChSystemSMC, ChContactMaterialSMC>(1, other, smooth, 0.0005);
    for (const V& v : {V(0, 0, -0.2), V(0.3, -0.1, -0.1), V(0, 0, 0.1)})
        for (const V& w : {V(0, 0, 0), V(1, 0.5, -2)})
            for (double step : {1e-3, 5e-3}) stiff(smooth, v, w, step);
}
CPP
flags=(-std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build"
    -isystem "$eigen")
link=(-L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core)
"${CXX:-$compiler}" "${flags[@]}" -c "$tmp/objects.cpp" -o "$tmp/objects.o" &
"${CXX:-$compiler}" "${flags[@]}" -c "$tmp/ChContactSMC.cpp" -o "$tmp/smc.o" &
wait -n
wait -n
"${CXX:-$compiler}" "$tmp/objects.o" "$tmp/smc.o" "${link[@]}" -o "$tmp/objects"
"${CXX:-$compiler}" "$tmp/objects.o" "${link[@]}" -o "$tmp/library"
{ "$tmp/objects"; "$tmp/library" compiled; } > "$tmp/table.csv"
mv "$tmp/table.csv" "$out/core-contact-objects.csv"
