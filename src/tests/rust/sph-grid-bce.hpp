// Host regression for rigid SPH marker registration, included in sph-wavetank.sh.
// Verify all registrations after the last addition, so a later body cannot change an earlier cloud.
static void check_body_sampling() {
    using utils::ChBodyGeometry;
    ChFsiProblemCartesian problem(0.25);
    auto& fluid = *problem.m_sysSPH;
    problem.m_sysFSI->m_sysSPH = problem.m_sysSPH;
    fluid.m_paramsH->d0 = 0.25;
    fluid.m_paramsH->num_bce_layers = 2;

    struct Expected {
        std::shared_ptr<ChBody> body;
        bool check_embedded;
        std::vector<ChVector3d> points;  // in the body's reference frame
    };
    std::vector<Expected> expected;
    const ChFramed shape({0.5, 0.125, -0.25}, QuatFromAngleY(0.37));
    const ChFramed com({0.1, -0.2, 0.3}, QuatFromAngleX(0.19));
    const ChFramed reference({1.25, -2, 3}, QuatFromAngleZ(-0.41));
    constexpr double radius = 0.75;
    constexpr double length = 1.5;
    ChAssertAlways(fluid.CreatePointsSphereInterior(radius, true).size() == 122);
    ChAssertAlways(fluid.CreatePointsSphereInterior(radius, false).size() == 150);

    for (bool cylinder : {false, true}) {
        auto geometry = std::make_shared<ChBodyGeometry>();
        if (cylinder)
            geometry->coll_cylinders.emplace_back(shape.GetPos(), shape.GetRotMat().GetAxisX(), radius, length);
        else
            geometry->coll_spheres.emplace_back(shape.GetPos(), radius);

        // Exercise both insertion orders and the omitted default immediately after a grid request.
        for (bool helper : {true, false}) {
            for (int mode : {0, 1, -1}) {
                const bool grid = mode == 1;
                auto body = std::make_shared<ChBodyAuxRef>();
                body->SetFrameCOMToRef(com);
                body->SetFrameRefToAbs(reference);
                if (!helper) {
                    if (mode < 0)
                        problem.AddRigidBody(body, geometry, false);
                    else
                        problem.AddRigidBody(body, geometry, false, grid);
                } else if (cylinder) {
                    if (mode < 0)
                        problem.AddRigidBodyCylinderX(body, shape, radius, length);
                    else
                        problem.AddRigidBodyCylinderX(body, shape, radius, length, grid);
                } else {
                    if (mode < 0)
                        problem.AddRigidBodySphere(body, shape.GetPos(), radius);
                    else
                        problem.AddRigidBodySphere(body, shape.GetPos(), radius, grid);
                }
                auto points = cylinder ? fluid.CreatePointsCylinderInterior(radius, length, !grid)
                                       : fluid.CreatePointsSphereInterior(radius, !grid);
                for (auto& point : points) {
                    if (cylinder)
                        point = geometry->coll_cylinders.front().rot.Rotate(point);
                    point += shape.GetPos();
                }
                expected.push_back({body, helper, points});
            }
        }
    }

    auto box = std::make_shared<ChBody>();
    const ChVector3d size(1, 1.25, 1.5);
    problem.AddRigidBodyBox(box, shape, size);
    auto points = fluid.CreatePointsBoxInterior(size);
    for (auto& point : points)
        point = shape.TransformPointLocalToParent(point);
    expected.push_back({box, true, points});

    auto custom = std::make_shared<ChBodyAuxRef>();
    custom->SetFrameRefToAbs(reference);
    std::vector<ChVector3d> supplied{{0, 0, 0}, {0.25, 0, 0}};
    problem.AddRigidBody(custom, supplied, shape, false);
    for (auto& point : supplied)
        point = shape.TransformPointLocalToParent(point);
    expected.push_back({custom, false, supplied});

    ChAssertAlways(fluid.m_bodies.size() == expected.size());
    ChAssertAlways(fluid.m_num_rigid_bodies == expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
        const auto& sample = expected[i];
        const auto& registered = fluid.m_bodies[i];
        ChAssertAlways(registered.fsi_body->body == sample.body && registered.fsi_body->index == i);
        ChAssertAlways(registered.check_embedded == sample.check_embedded);
        ChAssertAlways(problem.GetNumBCE(sample.body) == sample.points.size());
        ChAssertAlways(registered.bce.size() == sample.points.size());
        ChAssertAlways(registered.bce_ids.size() == sample.points.size());
        for (size_t j = 0; j < sample.points.size(); ++j) {
            const auto global = sample.body->GetFrameRefToAbs().TransformPointLocalToParent(sample.points[j]);
            const auto local = sample.body->GetFrameCOMToAbs().TransformPointParentToLocal(global);
            ChAssertAlways(registered.bce_ids[j] == int(i));
            ChAssertAlways((registered.bce[j] - global).Length() < 1e-12);
            ChAssertAlways((registered.bce_coords[j] - local).Length() < 1e-12);
        }
    }
}
