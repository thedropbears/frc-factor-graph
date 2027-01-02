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

#include <wpi/math/geometry/Pose2d.hpp>

#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>

#include <utility>

namespace frc_factor_graph
{

auto ProjectToSO3(const Eigen::Matrix3d & R_approx) -> gtsam::Rot3;

auto GroundPlaneCost(const gtsam::Pose3 & wTb_3d) -> double;

auto RefineCameraToTagGN(
  const gtsam::Pose3 & initial_cTt, const std::array<gtsam::Point3, 4> & tag_xyz,
  const std::array<wpi::math::Translation2d, 4> & measured_pixels, const gtsam::Cal3DS2 & calib,
  int max_iterations = 5) -> gtsam::Pose3;

auto CameraToTag(
  const frc_factor_graph::CornersObservation & observation, wpi::units::meter_t tag_size)
  -> std::pair<gtsam::Pose3, gtsam::Pose3>;

auto EstimateInitialPose(
  const frc_factor_graph::CornersObservation & observation, const wpi::math::Pose3d & tag_pose,
  double max_ambiguity = 0.2, double max_ground_cost = 0.05,
  wpi::units::meter_t tag_size = wpi::units::meter_t(wpi::units::inch_t(6.5)))
  -> std::optional<wpi::math::Pose2d>;

auto EstimateInitialPose(
  const frc_factor_graph::CornersObservation & observation, const wpi::math::Pose2d & robot_pose,
  const wpi::math::Rotation3d & tag_rotation,
  wpi::units::meter_t tag_size = wpi::units::meter_t(wpi::units::inch_t(6.5)))
  -> std::optional<gtsam::Pose3>;

}  // namespace frc_factor_graph
