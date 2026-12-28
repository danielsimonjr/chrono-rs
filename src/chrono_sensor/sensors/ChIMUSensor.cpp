// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2019 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Asher Elmquist
// =============================================================================
//
// Container classes for sensors that make up an IMU (accelerometer, gyroscope,
// magnetometer)
//
// =============================================================================

#include "chrono_sensor/sensors/ChIMUSensor.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {
namespace sensor {

ChAccelerometerSensor::ChAccelerometerSensor(std::shared_ptr<ChBody> parent,
                                             float updateRate,
                                             ChFrame<double> offsetPose,
                                             std::shared_ptr<ChNoiseModel> noise_model)
    : ChDynamicSensor(parent, updateRate, offsetPose) {
    m_filters.push_front(chrono_types::make_shared<ChFilterAccelerometerUpdate>(noise_model));
}

void ChAccelerometerSensor::PushKeyFrame() {
    // Subtract gravity in world axes before projecting each sample into the moving sensor frame.
    const auto point_acc = m_parent->PointAccelerationLocalToParent(m_offsetPose.GetPos());
    const auto specific_force = point_acc - m_parent->GetSystem()->GetGravitationalAcceleration();
    const auto sensor_rotation = m_parent->GetRot() * m_offsetPose.GetRot();
    m_keyframes.push_back(sensor_rotation.RotateBack(specific_force));
}

void ChAccelerometerSensor::ClearKeyFrames() {
    m_keyframes.clear();
}

ChGyroscopeSensor::ChGyroscopeSensor(std::shared_ptr<ChBody> parent,
                                     float updateRate,
                                     ChFrame<double> offsetPose,
                                     std::shared_ptr<ChNoiseModel> noise_model)
    : ChDynamicSensor(parent, updateRate, offsetPose) {
    m_filters.push_front(chrono_types::make_shared<ChFilterGyroscopeUpdate>(noise_model));
}

void ChGyroscopeSensor::PushKeyFrame() {
    m_keyframes.push_back(m_offsetPose.GetRot().RotateBack(m_parent->GetAngVelLocal()));
}

void ChGyroscopeSensor::ClearKeyFrames() {
    m_keyframes.clear();
}

ChMagnetometerSensor::ChMagnetometerSensor(std::shared_ptr<ChBody> parent,
                                           float updateRate,
                                           ChFrame<double> offsetPose,
                                           std::shared_ptr<ChNoiseModel> noise_model,
                                           ChVector3d gps_reference)
    : ChDynamicSensor(parent, updateRate, offsetPose), m_gps_reference(gps_reference) {
    m_filters.push_front(chrono_types::make_shared<ChFilterMagnetometerUpdate>(noise_model, gps_reference));
}

void ChMagnetometerSensor::PushKeyFrame() {
    ChFrame<double> frame = m_parent->ChFrame<double>::TransformLocalToParent(m_offsetPose);
    m_keyframes.push_back(frame);
}

void ChMagnetometerSensor::ClearKeyFrames() {
    m_keyframes.clear();
}

}  // namespace sensor
}  // namespace chrono
