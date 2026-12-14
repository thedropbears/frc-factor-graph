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

#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace frc_factor_graph
{
class Pose2BoundsFactor : public gtsam::NoiseModelFactorT<gtsam::Vector, gtsam::Pose2>
{
public:
  Pose2BoundsFactor(
    gtsam::Key key, double min_x, double max_x, double min_y, double max_y,
    const gtsam::SharedNoiseModel & model)
  : gtsam::NoiseModelFactorT<gtsam::Vector, gtsam::Pose2>(model, key),
    min_x_(min_x),
    max_x_(max_x),
    min_y_(min_y),
    max_y_(max_y)
  {
  }

  gtsam::Vector evaluateError(
    const gtsam::Pose2 & pose, gtsam::OptionalMatrixType H = OptionalNone) const override
  {
    // H should be 2x3 for x and y outputs relative to a 3-DOF Pose2 (x, y, theta)
    if (H) {
      *H = gtsam::Matrix::Zero(2, 3);
    }

    gtsam::Vector2 error(0.0, 0.0);

    // X-boundary penalty
    if (pose.x() < min_x_) {
      error(0) = pose.x() - min_x_;
      if (H) (*H)(0, 0) = 1.0;
    } else if (pose.x() > max_x_) {
      error(0) = pose.x() - max_x_;
      if (H) (*H)(0, 0) = 1.0;
    }

    // Y-boundary penalty
    if (pose.y() < min_y_) {
      error(1) = pose.y() - min_y_;
      if (H) (*H)(1, 1) = 1.0;
    } else if (pose.y() > max_y_) {
      error(1) = pose.y() - max_y_;
      if (H) (*H)(1, 1) = 1.0;
    }

    return error;
  }

private:
  double min_x_, max_x_, min_y_, max_y_;
};
}  // namespace frc_factor_graph
