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

#include "conversion.hpp"

#include <wpi/math/geometry/Translation2d.hpp>

#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <array>

namespace frc_factor_graph
{
class ApriltagPoseFactor : public gtsam::NoiseModelFactor2<gtsam::Pose2, gtsam::Pose3>
{
public:
  using Base = gtsam::NoiseModelFactor2<gtsam::Pose2, gtsam::Pose3>;
  using Camera = gtsam::PinholeCamera<gtsam::Cal3DS2>;
  using CornerPixels = std::array<gtsam::Point2, 4>;
  using CornerPoints3 = std::array<gtsam::Point3, 4>;

private:
  CornerPixels measured_;      // 4 detected pixel corners [u, v]
  CornerPoints3 tag_corners_;  // 4 known corners in tag local frame
  gtsam::Pose3 bTc_;  // Body (+X fwd, +Y left, +Z up) to Optical Camera (+Z fwd, +X right, +Y down)
  gtsam::Cal3DS2 K_;

public:
  ApriltagPoseFactor(
    gtsam::Key pose2_key, gtsam::Key tag_pose3_key, const CornerPixels & measured,
    double tag_size_meters, const gtsam::Pose3 & bTc_optical, const gtsam::Cal3DS2 & K,
    const gtsam::SharedNoiseModel & model)
  : Base(model, pose2_key, tag_pose3_key), measured_(measured), bTc_(bTc_optical), K_(K)
  {
    // WPILib AprilTag frame: +X out of tag face, +Y right (when facing tag), +Z up
    // Winding order: bottom-left, bottom-right, top-right, top-left (CCW in image)
    tag_corners_ = ApriltagCorners(wpi::math::Pose3d(), wpi::units::meter_t(tag_size_meters));
  }

  gtsam::Vector evaluateError(
    const gtsam::Pose2 & wTb_2d, const gtsam::Pose3 & wTt, gtsam::OptionalMatrixType H1 = nullptr,
    gtsam::OptionalMatrixType H2 = nullptr) const override
  {
    // 1. Lift Pose2 -> Pose3 (z = 0, roll = 0, pitch = 0)
    const gtsam::Pose3 wTb(
      gtsam::Rot3::Yaw(wTb_2d.theta()), gtsam::Point3(wTb_2d.x(), wTb_2d.y(), 0.0));

    // 2. Compose world-to-camera pose with analytical Jacobian wrt wTb
    gtsam::Matrix66 H_wc_wb;
    const gtsam::Pose3 wTc = wTb.compose(bTc_, H1 ? &H_wc_wb : nullptr, nullptr);

    // Precompute d(wTc) / d(Pose2) [6x3]
    gtsam::Matrix63 H_wc_pose2 = gtsam::Matrix63::Zero();
    if (H1) {
      // J_lift maps [dx, dy, dtheta] -> [dwx, dwy, dwz, dvx, dvy, dvz]
      gtsam::Matrix63 J_lift = gtsam::Matrix63::Zero();
      J_lift(2, 2) = 1.0;  // dwz / dtheta
      J_lift(3, 0) = 1.0;  // dvx / dx
      J_lift(4, 1) = 1.0;  // dvy / dy
      H_wc_pose2 = H_wc_wb * J_lift;

      H1->resize(8, 3);
    }

    if (H2) {
      H2->resize(8, 6);
    }

    const Camera camera(wTc, K_);
    gtsam::Vector8 error;

    // 3. Project each of the 4 corners and fill 2-row Jacobian blocks
    for (int i = 0; i < 4; ++i) {
      gtsam::Matrix36 H_pw_wt;
      const gtsam::Point3 p_w =
        wTt.transformFrom(tag_corners_[i], H2 ? &H_pw_wt : nullptr, nullptr);

      gtsam::Matrix26 H_u_wc;
      gtsam::Matrix23 H_u_pw;
      const gtsam::Point2 u_pred =
        camera.project(p_w, H1 ? &H_u_wc : nullptr, H2 ? &H_u_pw : nullptr);

      error.segment<2>(2 * i) = u_pred - measured_[i];

      if (H1) {
        H1->block<2, 3>(2 * i, 0) = H_u_wc * H_wc_pose2;
      }
      if (H2) {
        H2->block<2, 6>(2 * i, 0) = H_u_pw * H_pw_wt;
      }
    }

    return error;
  }
};
}  // namespace frc_factor_graph
