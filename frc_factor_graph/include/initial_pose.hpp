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
#include "observation.hpp"

#include <Eigen/Dense>
#include <Eigen/SVD>
#include <wpi/math/geometry/Pose2d.hpp>

#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <ranges>
#include <utility>

inline auto ProjectToSO3(const Eigen::Matrix3d & R_approx) -> gtsam::Rot3
{
  Eigen::JacobiSVD<Eigen::Matrix3d> r_svd(R_approx, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d R = r_svd.matrixU() * r_svd.matrixV().transpose();
  if (std::signbit(R.determinant())) {
    Eigen::DiagonalMatrix<double, 3> fix(1.0, 1.0, -1.0);
    R = r_svd.matrixU() * fix * r_svd.matrixV().transpose();
  }
  return gtsam::Rot3(R);
}

inline auto GroundPlaneCost(const gtsam::Pose3 & wTb_3d) -> double
{
  const double z_err = wTb_3d.z();
  const double roll = wTb_3d.rotation().roll();
  const double pitch = wTb_3d.rotation().pitch();

  // Weight z error (meters) and tilt error (radians)
  return (z_err * z_err) + 0.5 * (roll * roll + pitch * pitch);
}

inline auto CameraToTag(
  const frc_factor_graph::CornersObservation & observation, wpi::units::meter_t tag_size)
  -> std::pair<gtsam::Pose3, gtsam::Pose3>
{
  using frc_factor_graph::ToGtsam;
  using frc_factor_graph::ToWpi;

  const auto tag_xyz = frc_factor_graph::ApriltagCorners(wpi::math::Pose3d(), tag_size);

  // 1. Build 8x9 DLT matrix from normalized camera coordinates
  Eigen::Matrix<double, 8, 9> A;
  for (auto i = 0u; i < 4; i++) {
    const auto corner = observation.corners[i];
    const gtsam::Point2 norm_pt =
      ToGtsam(observation.camera_calibration).calibrate(ToGtsam(corner));
    const double Y = tag_xyz[i].y();
    const double Z = tag_xyz[i].z();
    const double u = norm_pt.x();
    const double v = norm_pt.y();

    A.row(2 * i) << -Y, -Z, -1.0, 0.0, 0.0, 0.0, u * Y, u * Z, u;
    A.row(2 * i + 1) << 0.0, 0.0, 0.0, -Y, -Z, -1.0, v * Y, v * Z, v;
  }

  // 2. Solve for Homography H = [r2, r3, t] via SVD
  Eigen::JacobiSVD<Eigen::Matrix<double, 8, 9>> svd(A, Eigen::ComputeFullV);
  Eigen::VectorXd h = svd.matrixV().col(8);

  Eigen::Matrix3d H;
  H << h(0), h(1), h(2), h(3), h(4), h(5), h(6), h(7), h(8);

  // Enforce positive depth (Z_cam > 0 in GTSAM optical frame)
  if (std::signbit(H(2, 2))) {
    H = -H;
  }

  // 3. Decompose H into Candidate 1 (direct homography solution)
  const double scale = 0.5 * (H.col(0).norm() + H.col(1).norm());
  const Eigen::Vector3d r2 = H.col(0) / scale;
  const Eigen::Vector3d r3 = H.col(1) / scale;
  const Eigen::Vector3d t = H.col(2) / scale;
  const Eigen::Vector3d r1 = r2.cross(r3);

  Eigen::Matrix3d R1_approx;
  R1_approx.col(0) = r1;
  R1_approx.col(1) = r2;
  R1_approx.col(2) = r3;

  const gtsam::Point3 t_cam(t);
  const gtsam::Pose3 cTt_1(ProjectToSO3(R1_approx), t_cam);

  // 4. Construct Candidate 2 (planar flip across line-of-sight ray v)
  const Eigen::Vector3d v = t.normalized();
  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity() - 2.0 * (v * v.transpose());

  Eigen::Matrix3d R2_approx;
  R2_approx.col(0) = -M * r1;
  R2_approx.col(1) = M * r2;
  R2_approx.col(2) = M * r3;

  const gtsam::Pose3 cTt_2(ProjectToSO3(R2_approx), t_cam);

  return {cTt_1, cTt_2};
}

/**
 * Estimates initial robot Pose2 from 4 AprilTag corners and rejects ambiguous flips.
 *
 * @param max_ambiguity   Maximum allowed ratio min_cost / max_cost (typical: 0.15 - 0.25).
 * @param max_ground_cost Maximum allowed ground-plane error for the winning pose
 *                        (rejects bad detections where neither pose sits on the floor).
 * @return std::nullopt if the detection is too ambiguous or violates the ground plane.
 */
inline auto EstimateInitialPose(
  const frc_factor_graph::CornersObservation & observation, const wpi::math::Pose3d & tag_pose,
  double max_ambiguity = 0.2, double max_ground_cost = 0.05,
  wpi::units::meter_t tag_size = wpi::units::meter_t(wpi::units::inch_t(6.5)))
  -> std::optional<wpi::math::Pose2d>
{
  using frc_factor_graph::ToGtsam;
  using frc_factor_graph::ToWpi;

  const auto [cTt_1, cTt_2] = CameraToTag(observation, tag_size);

  // 5. Chain World -> Tag -> Camera -> Robot Body
  const auto wTt = ToGtsam(tag_pose);

  const gtsam::Pose3 cTb = ToGtsam(observation.base_to_camera).inverse();
  const gtsam::Pose3 wTb_1 = wTt.compose(cTt_1.inverse()).compose(cTb);
  const gtsam::Pose3 wTb_2 = wTt.compose(cTt_2.inverse()).compose(cTb);

  const double cost_1 = GroundPlaneCost(wTb_1);
  const double cost_2 = GroundPlaneCost(wTb_2);

  const bool pick_second = (cost_1 > cost_2);
  const gtsam::Pose3 & best_wTb = pick_second ? wTb_2 : wTb_1;
  const double min_cost = pick_second ? cost_2 : cost_1;
  const double max_cost = pick_second ? cost_1 : cost_2;

  // 6. Compute ambiguity ratio and apply thresholds
  const double ambiguity = min_cost / (max_cost + 1e-9);
  auto yaw_diff = wTb_1.rotation().yaw() - wTb_2.rotation().yaw();
  while (yaw_diff >= 2. * std::numbers::pi) {
    yaw_diff -= 2. * std::numbers::pi;
  }
  while (yaw_diff <= -2. * std::numbers::pi) {
    yaw_diff += 2. * std::numbers::pi;
  }
  const auto ambiguity_failed = ambiguity > max_ambiguity && std::abs(yaw_diff) > 0.1;
  if (ambiguity_failed || min_cost > max_ground_cost) {
    return std::nullopt;
  }

  return ToWpi(gtsam::Pose2(best_wTb.x(), best_wTb.y(), best_wTb.rotation().yaw()));
}

inline auto EstimateInitialPose(
  const frc_factor_graph::CornersObservation & observation, const wpi::math::Pose2d & robot_pose,
  double max_ambiguity = 0.2, double max_ground_cost = 0.05,
  wpi::units::meter_t tag_size = wpi::units::meter_t(wpi::units::inch_t(6.5))) -> gtsam::Pose3
{
  using frc_factor_graph::ToGtsam;
  using frc_factor_graph::ToWpi;

  const auto [cTt_1, cTt_2] = CameraToTag(observation, tag_size);

  // 5. Chain World -> Base -> Camera -> Tag
  const gtsam::Pose3 wTc =
    ToGtsam(wpi::math::Pose3d(robot_pose)).compose(ToGtsam(observation.base_to_camera));
  const gtsam::Pose3 wTt_1 = wTc.compose(cTt_1);
  const gtsam::Pose3 wTt_2 = wTc.compose(cTt_2);

  auto upright_tilt_error = [](const gtsam::Pose3 & wTt) {
    const double roll = wTt.rotation().roll();
    const double pitch = wTt.rotation().pitch();
    return roll * roll + pitch * pitch;
  };
  return (upright_tilt_error(wTt_1) <= upright_tilt_error(wTt_2)) ? wTt_1 : wTt_2;
}

inline auto InitialCornerPositions(
  const frc_factor_graph::CornersObservation & observation, const wpi::math::Pose2d & robot_pose,
  wpi::units::meter_t tag_size = wpi::units::meter_t(wpi::units::inch_t(6.5)))
  -> std::array<gtsam::Point3, 4>
{
  using frc_factor_graph::ToGtsam;

  const auto calib = ToGtsam(observation.camera_calibration);
  std::array<gtsam::Point2, 4> norm_pts;
  for (int i = 0; i < 4; ++i) {
    norm_pts[i] = calib.calibrate(ToGtsam(observation.corners[i]));
  }

  // Average apparent side length on the normalized plane
  double sum_edge = 0.0;
  for (int i = 0; i < 4; ++i) {
    sum_edge += (norm_pts[(i + 1) % 4] - norm_pts[i]).norm();
  }
  double avg_edge = sum_edge / 4.0;
  double est_z = tag_size.value() / avg_edge;

  gtsam::Pose3 w_T_b(ToGtsam(robot_pose));

  std::array<gtsam::Point3, 4> world_corners;
  for (int i = 0; i < 4; ++i) {
    // 3D point in GTSAM optical frame (+Z forward, +X right, +Y down)
    gtsam::Point3 p_optical(norm_pts[i].x() * est_z, norm_pts[i].y() * est_z, est_z);

    // Transform to robot body frame, then world frame
    world_corners[i] =
      w_T_b.transformFrom(ToGtsam(observation.base_to_camera).transformFrom(p_optical));
  }
  return world_corners;
}
