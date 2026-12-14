/*
 * Copyright 2026, The Drop Bears - FRC Team 4774
 * Copyright 2026, The Warriors of East Harlem - FRC Team 1880
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted
 * provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions
 * and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of
 * conditions and the following disclaimer in the documentation and/or other materials provided with
 * the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to
 * endorse or promote products derived from this software without specific prior written permission.
 */

#pragma once

#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace frc_factor_graph
{
// Unary factor relating body-frame twist V(k) = [vx_body, vy_body, omega]
// to a single swerve module's measured body-frame velocity [vx_mod, vy_mod].
class SwerveModuleVelocityFactor : public gtsam::NoiseModelFactorN<gtsam::Vector3>
{
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Vector3>;

  SwerveModuleVelocityFactor(
    gtsam::Key vel_key, const gtsam::Point2 & module_position,
    const gtsam::Vector2 & measured_module_vel_body, const gtsam::SharedNoiseModel & model)
  : Base(model, vel_key),
    rx_(module_position.x()),
    ry_(module_position.y()),
    measured_(measured_module_vel_body)
  {
  }

  gtsam::Vector evaluateError(
    const gtsam::Vector3 & twist, gtsam::OptionalMatrixType H = nullptr) const override
  {
    const double vx = twist[0];
    const double vy = twist[1];
    const double omega = twist[2];

    gtsam::Vector2 pred(vx - omega * ry_, vy + omega * rx_);

    if (H) {
      // Jacobian wrt [vx, vy, omega] (2x3)
      *H = (gtsam::Matrix23() << 1.0, 0.0, -ry_, 0.0, 1.0, rx_).finished();
    }

    return pred - measured_;
  }

private:
  double rx_;
  double ry_;
  gtsam::Vector2 measured_;
};

}  // namespace frc_factor_graph
