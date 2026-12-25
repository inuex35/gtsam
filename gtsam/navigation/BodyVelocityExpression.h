/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/navigation/BodyVelocityFactor.h>
#include <gtsam/nonlinear/expressions.h>

namespace gtsam {

/// Predict sensor-frame velocity (m/s) from navigation pose and velocity.
/// Supply bias-corrected body angular velocity (rad/s) for this measurement.
/// The sensor pose in the body may be constant, a Pose3 key, or a composition
/// of independently calibrated rotation and translation expressions.
/// Multiply the result by a Double_ expression for a sensor scale.
inline Vector3_ bodyVelocity(const Expression<Pose3>& pose,
                             const Vector3_& velocity,
                             const Vector3& angularVelocity,
                             const Expression<Pose3>& body_P_sensor) {
  auto predict = [angularVelocity](const Pose3& state, const Vector3& speed,
                                   const Pose3& mounting,
                                   OptionalJacobian<3, 6> H_pose,
                                   OptionalJacobian<3, 3> H_velocity,
                                   OptionalJacobian<3, 6> H_mounting) {
    return BodyVelocityFactor::SensorVelocity(state, speed, angularVelocity,
                                              mounting, H_pose, H_velocity,
                                              H_mounting);
  };
  return Vector3_(predict, pose, velocity, body_P_sensor);
}

/// Construct the mounting from a sensor-to-body rotation and a lever arm
/// expressed in body axes (m). Each argument can be a constant or a key.
inline Vector3_ bodyVelocity(const Expression<Pose3>& pose,
                             const Vector3_& velocity,
                             const Vector3& angularVelocity,
                             const Expression<Rot3>& rotation,
                             const Vector3_& leverArm) {
  return bodyVelocity(pose, velocity, angularVelocity,
                      Expression<Pose3>(Pose3::Create, rotation, leverArm));
}

}  // namespace gtsam
