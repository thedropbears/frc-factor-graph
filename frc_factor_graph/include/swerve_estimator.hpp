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

/*
 * Copyright 2026, The Drop Bears - FRC Team 4774
 * Copyright 2026, The Warriors of East Harlem - FRC Team 1880
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software without
 * specific prior written permission.
 */

#pragma once

#include "field_limits.hpp"
#include "key_timestamp.hpp"
#include "observation.hpp"

#include <Eigen/Eigenvalues>
#include <wpi/fields/Field.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/system/Timer.hpp>

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/PlanarGyroFactor.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/KnownLandmarkFactor.h>

#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <queue>
#include <utility>
#include <vector>

namespace frc_factor_graph
{
using wpi::math::Pose2d;
using wpi::math::Pose3d;
using wpi::math::Rotation2d;
using wpi::math::Twist2d;

struct FloatingTag
{
  gtsam::Key key;
  gtsam::Pose3 pose;
  gtsam::Matrix6 noise;
};

auto InflateAndClampPose3Covariance(
  const gtsam::Matrix6 & saved_cov, double scale = 1.5,
  double min_rot_std_rad = 0.02,  // ~1.15 deg minimum uncertainty
  double min_trans_std_m = 0.03   // 3 cm minimum uncertainty
  ) -> gtsam::Matrix6;

class SwerveDrivePoseEstimator
{
public:
  SwerveDrivePoseEstimator(
    const std::vector<wpi::math::Translation2d> & swerve_module_positions,
    const wpi::fields::Field & field, wpi::units::second_t window_size = wpi::units::second_t{3.0});

  auto AddObservation(const CornersObservation & obs) -> void;
  auto Update(
    const Rotation2d & imu_delta,
    const std::vector<wpi::math::SwerveModuleVelocity> & swerve_velocities,
    const wpi::units::second_t timestamp = {}) -> void;
  auto GetPose() const -> std::optional<Pose2d>;
  auto Reset() -> void;
  auto Reset(const Pose2d &, const wpi::units::second_t timestamp = {}) -> void;
  auto Print() const -> void;
  auto SetFloatingTagIds(const std::vector<int> floating_tags) -> void;
  auto EnforceFieldLimits(const bool enforce) -> void;
  auto GetFloatingTagPoses() -> std::vector<wpi::math::Pose3d>;

private:
  auto Initialise(const Pose2d &, const wpi::units::second_t timestamp = {}) -> void;
  auto ProcessCornersObservations(
    gtsam::NonlinearFactorGraph & new_factors, gtsam::Values & initial_values,
    gtsam::FixedLagSmoother::KeyTimestampMap & timestamps) -> void;
  auto AddMotionFactor(
    const uint64_t key_idx, const wpi::units::second_t timestamp,
    gtsam::NonlinearFactorGraph & new_factors, gtsam::Values & initial_values,
    gtsam::FixedLagSmoother::KeyTimestampMap & timestamps) -> void;

  const wpi::fields::Field field_;
  const FieldLimits field_limits_;
  bool enforce_field_limits_ = true;

  const std::vector<wpi::math::Translation2d> swerve_positions_;

  gtsam::IncrementalFixedLagSmoother smoother_;
  double window_size_;
  std::queue<CornersObservation> corners_observations_;
  uint64_t key_idx_ = 0;

  std::shared_ptr<gtsam::PlanarGyroParams> imu_params_;

  double tag_side_length_ = wpi::units::meter_t(wpi::units::inch_t(6.5)).value();
  std::vector<int> floating_tags_;
  using PoseNoise = std::pair<gtsam::Pose3, gtsam::Matrix6>;
  std::map<int, FloatingTag> seen_floating_tags_;
  uint64_t tag_key_idx_ = 0;
  bool has_seen_fixed_tag_ = false;

  Pose2d estimated_pose_;

  std::deque<KeyTimestamp> key_timestamps_;
  double prev_bias_;
  Rotation2d prev_imu_;
  bool initialised_pose_ = false;
  bool initialised_imu_ = false;
  int burn_in_ = 5;
};
}  // namespace frc_factor_graph
