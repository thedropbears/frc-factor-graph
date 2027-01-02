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

#include "swerve_estimator.hpp"

#include "apriltag_pose_factor.hpp"
#include "conversion.hpp"
#include "initial_pose.hpp"
#include "pose2_bounds_factor.hpp"
#include "swerve_module_velocity_factor.hpp"

#include <wpi/math/geometry/Pose3d.hpp>

#include <gtsam/geometry/Point2.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/PlanarGyroFactor.h>
#include <gtsam/nonlinear/WnoaFactor.h>
#include <gtsam/sam/BearingRangeFactor.h>
#include <gtsam/sam/RangeFactor.h>
#include <gtsam/slam/KnownLandmarkFactor.h>

// #undef GTSAM_THROW_CHEIRALITY_EXCEPTION
#include <gtsam/slam/PlanarProjectionFactor.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <vector>

using namespace gtsam;
using namespace wpi::math;
using gtsam::symbol_shorthand::B;  // gyro bias
using gtsam::symbol_shorthand::T;  // tag
using gtsam::symbol_shorthand::V;  // drivetrain velocity
using gtsam::symbol_shorthand::X;  // drivetrain pose

namespace frc_factor_graph
{
auto InflateAndClampPose3Covariance(
  const gtsam::Matrix6 & saved_cov, double scale, double min_rot_std_rad, double min_trans_std_m)
  -> gtsam::Matrix6
{
  // 1. Symmetrize to remove floating-point asymmetry from marginalization
  gtsam::Matrix6 cov = 0.5 * (saved_cov + saved_cov.transpose());

  // 2. Multiplicative inflation to counteract correlation double-counting
  cov *= scale;

  // 3. Clamp minimum eigenvalues on the 3x3 rotation block (indices 0..2)
  //    Copy into concrete gtsam::Matrix3 before passing to SelfAdjointEigenSolver
  const double min_rot_var = min_rot_std_rad * min_rot_std_rad;
  const gtsam::Matrix3 rot_block = cov.block<3, 3>(0, 0);
  Eigen::SelfAdjointEigenSolver<gtsam::Matrix3> rot_es(rot_block);
  if (rot_es.info() == Eigen::Success) {
    const gtsam::Vector3 clamped_rot_evals = rot_es.eigenvalues().cwiseMax(min_rot_var);
    cov.block<3, 3>(0, 0) =
      rot_es.eigenvectors() * clamped_rot_evals.asDiagonal() * rot_es.eigenvectors().transpose();
  }

  // 4. Clamp minimum eigenvalues on the 3x3 translation block (indices 3..5)
  const double min_trans_var = min_trans_std_m * min_trans_std_m;
  const gtsam::Matrix3 trans_block = cov.block<3, 3>(3, 3);
  Eigen::SelfAdjointEigenSolver<gtsam::Matrix3> trans_es(trans_block);
  if (trans_es.info() == Eigen::Success) {
    const gtsam::Vector3 clamped_trans_evals = trans_es.eigenvalues().cwiseMax(min_trans_var);
    cov.block<3, 3>(3, 3) = trans_es.eigenvectors() * clamped_trans_evals.asDiagonal() *
                            trans_es.eigenvectors().transpose();
  }

  // 5. Re-symmetrize and add a tiny numerical floor for positive-definiteness
  cov = 0.5 * (cov + cov.transpose());
  gtsam::Vector6 eps_floor;
  eps_floor << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
  cov += eps_floor.asDiagonal();

  return cov;
}

SwerveDrivePoseEstimator::SwerveDrivePoseEstimator(
  const std::vector<Translation2d> & swerve_module_positions, const wpi::fields::Field & field,
  wpi::units::second_t window_size)
: field_(field),
  field_limits_(
    FieldLimits{
      -field.GetOrigin().X().value(),
      field.GetLength().value() - field.GetOrigin().X().value(),
      -field.GetOrigin().Y().value(),
      field.GetWidth().value() - field.GetOrigin().Y().value(),
    }),
  swerve_positions_(swerve_module_positions),
  window_size_(window_size.value())
{
  ISAM2Params params;
  params.findUnusedFactorSlots = false;
  // QR factorisation and Dogleg optimisation are the most stable
  // Avoid indeterminate/unconstrained errors from numerical issues
  params.factorization = ISAM2Params::QR;
  params.optimizationParams = ISAM2DoglegParams();

  smoother_ = IncrementalFixedLagSmoother(window_size_, params);  // times are in s

  imu_params_ = std::make_shared<PlanarGyroParams>(0.01, 0.01);
}

auto SwerveDrivePoseEstimator::Reset() -> void
{
  initialised_pose_ = false;
  initialised_imu_ = false;
  burn_in_ = 5;
  has_seen_fixed_tag_ = false;
  seen_floating_tags_.clear();
  corners_observations_ = {};
}

auto SwerveDrivePoseEstimator::Reset(const wpi::math::Pose2d & pose, const wpi::units::second_t ts_)
  -> void
{
  Reset();
  Initialise(pose, ts_);
}

auto SwerveDrivePoseEstimator::Initialise(
  const wpi::math::Pose2d & pose, const wpi::units::second_t ts_) -> void
{
  // Seems to be weirdness about when a function call used as default value is executed
  const auto timestamp = ts_ == wpi::units::second_t{} ? wpi::Timer::GetTimestamp() : ts_;
  // Make a new instance of the smoother
  smoother_ = IncrementalFixedLagSmoother(smoother_.smootherLag(), smoother_.params());

  initialised_pose_ = true;
  initialised_imu_ = false;
  has_seen_fixed_tag_ = false;
  seen_floating_tags_.clear();

  const gtsam::Vector3 sigmas{0.5, 0.5, 0.5};
  key_idx_ = 0;
  const auto pose_key = X(key_idx_);
  const auto bias_key = B(key_idx_);
  const auto vel_key = V(key_idx_);

  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values initial_values;
  gtsam::FixedLagSmoother::KeyTimestampMap timestamps;

  const auto gtsam_pose = ToGtsam(pose);
  new_factors.addPrior(pose_key, gtsam_pose, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  initial_values.insert(pose_key, gtsam_pose);
  new_factors.addPrior(vel_key, Vector3{}, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  initial_values.insert(vel_key, Vector3{});
  new_factors.addPrior(bias_key, 0.0, Diagonal::Sigmas(Vector1(1)));
  initial_values.insert(bias_key, 0.0);
  prev_bias_ = 0.0;

  timestamps[pose_key] = timestamp.value();
  timestamps[vel_key] = timestamp.value();
  timestamps[bias_key] = timestamp.value();

  key_timestamps_.clear();
  key_timestamps_.push_back({key_idx_, timestamp, gtsam_pose, Vector3{}});
  smoother_.update(new_factors, initial_values, timestamps);

  estimated_pose_ = pose;
}

auto SwerveDrivePoseEstimator::EnforceFieldLimits(const bool enforce) -> void
{
  enforce_field_limits_ = enforce;
}

auto SwerveDrivePoseEstimator::AddObservation(const CornersObservation & obs) -> void
{
  if (burn_in_ > 0) [[unlikely]] {
    burn_in_--;
    return;
  }
  if (!initialised_pose_) [[unlikely]] {
    if (!floating_tags_.contains(obs.tag_id)) {
      // Back project this observation to initialise the filter
      const auto tag_pose = field_.GetTagPose(obs.tag_id);
      if (!tag_pose) {
        return;
      }
      const auto estimated_robot_pose = EstimateInitialPose(obs, *tag_pose);
      if (estimated_robot_pose) {
        Initialise(*estimated_robot_pose);
        corners_observations_.push(obs);
      }
    }
    return;
  }
  if (!initialised_imu_) [[unlikely]] {
    return;
  }
  corners_observations_.push(obs);
}

auto SwerveDrivePoseEstimator::Update(
  const Rotation2d & imu_rotation,
  const std::vector<wpi::math::SwerveModuleVelocity> & swerve_velocities,
  const wpi::units::second_t ts_) -> void
{
  // If this is the first update, then we can't add between factors
  // Initialisation happens in Reset() to give us an initial pose
  if (!initialised_pose_) [[unlikely]] {
    return;
  }
  if (!initialised_imu_) [[unlikely]] {
    prev_imu_ = imu_rotation;
    initialised_imu_ = true;
    return;
  }

  // Seems to be weirdness about when a function call used as default value is executed
  const auto timestamp = ts_ == wpi::units::second_t{} ? wpi::Timer::GetTimestamp() : ts_;
  const auto dt = (timestamp - key_timestamps_.back().timestamp).value();

  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values initial_values;
  gtsam::FixedLagSmoother::KeyTimestampMap timestamps;

  // We are tracking robot pose, robot velocity and imu bias
  key_idx_++;
  const auto pose_key = X(key_idx_);
  const auto vel_key = V(key_idx_);
  const auto bias_key = B(key_idx_);
  const auto prev_pose_key = X(key_idx_ - 1);
  const auto prev_bias_key = B(key_idx_ - 1);

  // First create a factor between the previous pose and velocity and current pose and velocity
  // Use a function to do it - we do the same thing when we get an observation
  AddMotionFactor(key_idx_, timestamp, new_factors, initial_values, timestamps);

  // Create factors for the IMU reading
  // One is for rotation<->pose, and the other for bias estimation
  const auto imu_delta = ToGtsam(imu_rotation - prev_imu_);
  new_factors.add(
    PlanarGyroFactor::FromRotation(prev_pose_key, pose_key, bias_key, imu_params_, imu_delta, dt));
  new_factors.add(PlanarGyroBiasFactor(prev_bias_key, bias_key, imu_params_));
  initial_values.insert(bias_key, prev_bias_);

  // Create factors for the swerve module velocities
  const auto base_wheel_noise = gtsam::noiseModel::Isotropic::Sigma(2, 0.05);  // 0.05 m/s std dev
  const auto robust_wheel_noise = gtsam::noiseModel::Robust::Create(
    gtsam::noiseModel::mEstimator::Huber::Create(1.345), base_wheel_noise);
  for (const auto & [pos, vel] : std::views::zip(swerve_positions_, swerve_velocities)) {
    new_factors.emplace_shared<SwerveModuleVelocityFactor>(
      vel_key, ToGtsam(pos), ToGtsam(vel), robust_wheel_noise);
  }
  // Add field limits if we are enforcing that too
  if (enforce_field_limits_) {
    new_factors.emplace_shared<Pose2BoundsFactor>(
      pose_key, field_limits_.x_min, field_limits_.x_max, field_limits_.y_min, field_limits_.y_max,
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2{0.0001, 0.0001}));
  }

  if (!smoother_.getISAM2().valueExists(pose_key)) {
    // Calculate a between factor for our new odometry
  }
  timestamps[pose_key] = timestamp.value();
  timestamps[vel_key] = timestamp.value();
  timestamps[bias_key] = timestamp.value();
  // Prune any key-timestamps outside the sliding window
  while (!key_timestamps_.empty() &&
         (timestamp - key_timestamps_.front().timestamp).value() > window_size_) {
    key_timestamps_.pop_front();
  }

  // Process any observations now that we have the odom up to date
  ProcessCornersObservations(new_factors, initial_values, timestamps);

  smoother_.update(new_factors, initial_values, timestamps);

  // Update output variables
  const auto prev_pose = smoother_.calculateEstimate<Pose2>(pose_key);
  const auto prev_vel = smoother_.calculateEstimate<Vector3>(vel_key);
  key_timestamps_.push_back({key_idx_, timestamp, prev_pose, prev_vel});
  prev_bias_ = smoother_.calculateEstimate<double>(bias_key);
  prev_imu_ = imu_rotation;
  estimated_pose_ = ToWpi(prev_pose);

  // Get all the floating tag poses
  for (const auto & [key, timestamp] : smoother_.timestamps()) {
    if (gtsam::Symbol(key).chr() == 't') {
      const auto tag_pair = std::ranges::find_if(
        seen_floating_tags_, [key](const auto & pair) { return pair.second.key == key; });
      if (tag_pair != seen_floating_tags_.end()) {
        auto id = tag_pair->first;
        auto tag_est = tag_pair->second;
        tag_est.pose = smoother_.calculateEstimate<Pose3>(tag_est.key);
        tag_est.noise = smoother_.marginalCovariance(tag_est.key);
        seen_floating_tags_[id] = tag_est;
      }
    }
  }
}

auto SwerveDrivePoseEstimator::GetPose() const -> std::optional<Pose2d>
{
  if (!initialised_pose_) {
    return std::nullopt;
  }
  return estimated_pose_;
}

auto SwerveDrivePoseEstimator::GetFloatingTagPoses() -> std::vector<wpi::math::Pose3d>
{
  std::vector<wpi::math::Pose3d> poses;
  for (const auto & [id, estimate] : seen_floating_tags_) {
    poses.push_back(ToWpi(estimate.pose));
  }
  return poses;
}

auto SwerveDrivePoseEstimator::Print() const -> void
{
  smoother_.getFactors().print();
}

auto SwerveDrivePoseEstimator::SetFloatingTags(
  const std::map<int, wpi::math::Rotation3d> & floating_tags) -> void
{
  floating_tags_ = floating_tags;
}

auto SwerveDrivePoseEstimator::ProcessCornersObservations(
  gtsam::NonlinearFactorGraph & new_factors, gtsam::Values & initial_values,
  gtsam::FixedLagSmoother::KeyTimestampMap & timestamps) -> void
{
  const auto earliest_odom = key_timestamps_.front().timestamp;
  uint64_t key_idx = key_idx_ * 1'000'000;

  while (!corners_observations_.empty()) {
    const auto obs = corners_observations_.front();
    corners_observations_.pop();

    if (obs.timestamp < earliest_odom) {
      // If this observation is before our first odom, throw it away
      continue;
    }

    auto pose_key = X(key_idx);
    // Check if we have already added a motion factor for this timestamp
    auto it = std::ranges::find_if(timestamps, [obs](const auto & entry) {
      const auto & [key, ts] = entry;
      // An exact match on the timestamp is okay because an observation
      // with multiple tags will have the exact same timestamp
      return ts == obs.timestamp.value() && gtsam::symbolChr(key) == 'x';
    });
    if (it != timestamps.end()) {
      pose_key = it->first;
    } else {
      AddMotionFactor(key_idx, obs.timestamp, new_factors, initial_values, timestamps);
    }

    if (!floating_tags_.contains(obs.tag_id)) {
      // Fixed tag
      const auto tag = field_.GetTagPose(obs.tag_id);
      if (!tag) {
        continue;
      }

      const auto base_noise = gtsam::noiseModel::Isotropic::Sigma(2, obs.pixel_uncertainty);
      const auto huber = gtsam::noiseModel::mEstimator::Huber::Create(1.345);
      const auto corner_noise = gtsam::noiseModel::Robust::Create(huber, base_noise);

      for (const auto & [image_corner, field_corner] :
           std::views::zip(obs.corners, ApriltagCorners(*tag))) {
        const auto factor = gtsam::PlanarProjectionFactor1(
          pose_key, field_corner, ToGtsam(image_corner), ToGtsam(obs.base_to_camera),
          ToGtsam(obs.camera_calibration), corner_noise);
        new_factors.add(factor);
      }
      has_seen_fixed_tag_ = true;
    } else {
      // Floating tag
      // Don't add unless we have seen a fixed tag first, otherwise
      // the result will be unconstrained
      if (!has_seen_fixed_tag_) {
        continue;
      }

      auto tag_key = T(tag_key_idx_++);
      // Check if we have seen this tag before
      if (seen_floating_tags_.contains(obs.tag_id)) {
        // We have it, but it might not be current
        auto tag_est = seen_floating_tags_[obs.tag_id];
        if (smoother_.timestamps().contains(tag_est.key)) {
          // Still current
          tag_key = tag_est.key;
        } else {
          // Has been marginalised out
          // Use the new key, but set a prior based on previous estimates
          tag_est.key = tag_key;
          initial_values.insert(tag_key, tag_est.pose);
          const auto prior_noise =
            gtsam::noiseModel::Gaussian::Covariance(InflateAndClampPose3Covariance(tag_est.noise));
          new_factors.addPrior(tag_key, tag_est.pose, prior_noise);
          seen_floating_tags_[obs.tag_id] = tag_est;
        }
      } else {
        // Completely new so estimate initial position
        const auto tag_pose = EstimateInitialPose(obs, estimated_pose_, floating_tags_[obs.tag_id]);
        if (tag_pose) {
          initial_values.insert(tag_key, *tag_pose);
          auto ft = FloatingTagEstimate(
            tag_key, *tag_pose, {});  // Noise will be updated by the smoother update step
          seen_floating_tags_[obs.tag_id] = ft;
        } else {
          // Cannot get tag estimate that is aligned with the provided rotation
          continue;
        }
      }

      const auto base_noise = gtsam::noiseModel::Isotropic::Sigma(8, obs.pixel_uncertainty);
      const auto huber = gtsam::noiseModel::mEstimator::Huber::Create(1.345);
      const auto corner_noise = gtsam::noiseModel::Robust::Create(huber, base_noise);

      const auto factor = ApriltagPoseFactor(
        pose_key, tag_key, ToGtsam(obs.corners), tag_side_length_, ToGtsam(obs.base_to_camera),
        ToGtsam(obs.camera_calibration), corner_noise);
      new_factors.add(factor);
      timestamps[tag_key] = obs.timestamp.value();
    }
    key_idx++;
  }
}

auto SwerveDrivePoseEstimator::AddMotionFactor(
  const uint64_t key_idx, const wpi::units::second_t timestamp,
  gtsam::NonlinearFactorGraph & new_factors, gtsam::Values & initial_values,
  gtsam::FixedLagSmoother::KeyTimestampMap & timestamps) -> void
{
  // q_psd_diag = power spectral density of white noise on body acceleration [ax, ay, alpha]
  const Vector3 q_psd_diag(2.0, 2.0, 7.0);  // Tune to max expected robot accel^2 / Hz
  const auto pose_key = X(key_idx);
  const auto vel_key = V(key_idx);

  // Find the previous entry immediately before this time
  const auto prev =
    std::ranges::partition_point(
      key_timestamps_, [timestamp](const auto kt) { return kt.timestamp <= timestamp; }) -
    1;
  if (initial_values.exists(pose_key) || smoother_.timestamps().contains(pose_key)) {
    // State and factors already exist for this timestamp
    return;
  }
  const auto prev_pose_key = X(prev->key_idx);
  const auto prev_vel_key = V(prev->key_idx);
  const auto dt = (timestamp - prev->timestamp).value();

  new_factors.emplace_shared<gtsam::WnoaMotionFactor<Pose2>>(
    prev_pose_key, prev_vel_key, pose_key, vel_key, dt, q_psd_diag);
  initial_values.insert(pose_key, prev->pose.compose(Pose2::Expmap(prev->vel * dt)));
  initial_values.insert(vel_key, prev->vel);
  timestamps[pose_key] = timestamp.value();
  timestamps[vel_key] = timestamp.value();
}
}  // namespace frc_factor_graph
