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

#include "estimator.hpp"

#include "conversion.hpp"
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

#undef GTSAM_THROW_CHEIRALITY_EXCEPTION
#include <gtsam/slam/PlanarProjectionFactor.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <print>
#include <vector>

using namespace gtsam;
using namespace wpi::math;
using gtsam::symbol_shorthand::B;  // gyro bias
using gtsam::symbol_shorthand::C;  // corner
using gtsam::symbol_shorthand::L;  // landmark
using gtsam::symbol_shorthand::V;  // drivetrain velocity
using gtsam::symbol_shorthand::X;  // drivetrain pose

namespace gtsam_apriltag
{
Estimator::Estimator(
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
  odometry_noise_(gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3{0.05, 0.05, 0.05}))
{
  ISAM2Params params;
  params.findUnusedFactorSlots = true;
  // QR factorisation and Dogleg optimisation are the most stable
  // Avoid indeterminate/unconstrained errors from numerical issues
  params.factorization = ISAM2Params::QR;
  params.optimizationParams = ISAM2DoglegParams();

  smoother_ = IncrementalFixedLagSmoother(window_size.value(), params);  // times are in s

  imu_params_ = std::make_shared<PlanarGyroParams>(0.01, 0.01);
}

auto Estimator::Reset(const wpi::math::Pose2d & pose, const wpi::units::second_t ts_) -> void
{
  // Seems to be weirdness about when a function call used as default value is executed
  const auto timestamp = ts_ == wpi::units::second_t{} ? wpi::Timer::GetTimestamp() : ts_;
  // Make a new instance of the smoother
  smoother_ = IncrementalFixedLagSmoother(smoother_.smootherLag(), smoother_.params());
  timestamps_.clear();
  graph_.resize(0);
  values_.clear();

  initialised_ = true;
  has_seen_fixed_tag_ = false;

  const gtsam::Vector3 sigmas{0.5, 0.5, 0.5};
  key_idx = 0;
  const auto pose_key = X(key_idx);
  const auto bias_key = B(key_idx);
  const auto vel_key = V(key_idx);

  graph_.addPrior(pose_key, ToGtsam(pose), gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  values_.insert(pose_key, ToGtsam(pose));
  graph_.addPrior(vel_key, Vector3{}, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  values_.insert(vel_key, Vector3{});
  graph_.addPrior(bias_key, 0.0, Diagonal::Sigmas(Vector1(1)));
  values_.insert(bias_key, 0.0);

  timestamps_[pose_key] = timestamp.value();
  timestamps_[vel_key] = timestamp.value();
  timestamps_[bias_key] = timestamp.value();

  prev_pose_key_ = pose_key;
  prev_vel_key_ = vel_key;
  prev_bias_key_ = bias_key;
  prev_update_timestamp_ = timestamp;

  estimated_pose_ = pose;
}

auto Estimator::EnforceFieldLimits(const bool enforce) -> void
{
  enforce_field_limits_ = enforce;
}

auto Estimator::AddObservation(const TagObservation & obs) -> void
{
  tag_observations_.push(obs);
}

auto Estimator::AddObservation(const CornersObservation & obs) -> void
{
  corners_observations_.push(obs);
}

auto Estimator::Update(
  const Rotation2d & imu_rotation,
  const std::vector<wpi::math::SwerveModuleVelocity> & swerve_velocities,
  const wpi::units::second_t ts_) -> Pose2d
{
  // If this is the first update, then we can't add between factors
  // Initialisation happens in Reset() to give us an initial pose
  if (!initialised_) {
    return GetPose();
  }
  // Seems to be weirdness about when a function call used as default value is executed
  const auto timestamp = ts_ == wpi::units::second_t{} ? wpi::Timer::GetTimestamp() : ts_;
  const auto dt = (timestamp - prev_update_timestamp_).value();

  // We are tracking robot pose, robot velocity and imu bias
  key_idx++;
  const auto pose_key = X(key_idx);
  const auto vel_key = V(key_idx);
  const auto bias_key = B(key_idx);

  // First create a factor between the previous pose and velocity and current pose and velocity
  // q_psd_diag = power spectral density of white noise on body acceleration [ax, ay, alpha]
  const Vector3 q_psd_diag(2.0, 2.0, 7.0);  // Tune to max expected robot accel^2 / Hz
  graph_.emplace_shared<gtsam::WnoaMotionFactor<Pose2>>(
    prev_pose_key_, prev_vel_key_, pose_key, vel_key, dt, q_psd_diag);

  // Create factors for the IMU reading
  // One is for rotation<->pose, and the other for bias estimation
  const auto imu_delta = ToGtsam(imu_rotation - prev_imu_);
  graph_.add(
    PlanarGyroFactor::FromRotation(prev_pose_key_, pose_key, bias_key, imu_params_, imu_delta, dt));
  graph_.add(PlanarGyroBiasFactor(prev_bias_key_, bias_key, imu_params_));

  // Create factors for the swerve module velocities
  const auto base_wheel_noise = gtsam::noiseModel::Isotropic::Sigma(2, 0.05);  // 0.05 m/s std dev
  const auto robust_wheel_noise = gtsam::noiseModel::Robust::Create(
    gtsam::noiseModel::mEstimator::Huber::Create(1.345), base_wheel_noise);
  for (const auto & [pos, vel] : std::views::zip(swerve_positions_, swerve_velocities)) {
    graph_.emplace_shared<SwerveModuleVelocityFactor>(
      vel_key, ToGtsam(pos), ToGtsam(vel), robust_wheel_noise);
  }
  // Add field limits if we are enforcing that too
  if (enforce_field_limits_) {
    graph_.emplace_shared<Pose2BoundsFactor>(
      pose_key, field_limits_.x_min, field_limits_.x_max, field_limits_.y_min, field_limits_.y_max,
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2{0.0001, 0.0001}));
  }

  // Add initial values for all new keys
  values_.insert(pose_key, prev_pose_.compose(Pose2::Expmap(prev_vel_ * dt)));
  values_.insert(vel_key, prev_vel_);
  values_.insert(bias_key, prev_bias_);

  if (!smoother_.getISAM2().valueExists(pose_key)) {
    // Calculate a between factor for our new odometry
  }
  timestamps_[pose_key] = timestamp.value();
  timestamps_[vel_key] = timestamp.value();
  timestamps_[bias_key] = timestamp.value();

  // Process any observations now that we have the odom up to date
  // interpolator_.AddSample(timestamp, previous_odom_);
  ProcessObservations();

  smoother_.update(graph_, values_, timestamps_);
  /*for (size_t i = 0; i < 2; ++i) {  // Optionally perform multiple iSAM2 iterations
    smoother_.update();
  }*/

  timestamps_.clear();
  graph_.resize(0);
  values_.clear();

  prev_pose_ = smoother_.calculateEstimate<Pose2>(pose_key);
  prev_pose_key_ = pose_key;
  prev_vel_ = smoother_.calculateEstimate<Vector3>(vel_key);
  prev_vel_key_ = vel_key;
  prev_bias_ = smoother_.calculateEstimate<double>(bias_key);
  prev_bias_key_ = bias_key;
  prev_imu_ = imu_rotation;
  prev_update_timestamp_ = timestamp;
  estimated_pose_ = ToWpi(prev_pose_);

  return GetPose();
}

auto Estimator::GetPose() const -> Pose2d
{
  return estimated_pose_;
}

auto Estimator::Print() const -> void
{
  smoother_.getFactors().print();
  for (const auto id : floating_tags_) {
    const auto pos = smoother_.calculateEstimate<gtsam::Point2>(L(id));
    std::println("Floating tag {}: {}", id, pos);
  }
}

auto Estimator::SetOdometryStdDevs(const double x, const double y, const double theta) -> void
{
  odometry_noise_ = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3{x, y, theta});
}

auto Estimator::SetFloatingTagIds(const std::vector<int> floating_tags) -> void
{
  floating_tags_ = floating_tags;
}

auto Estimator::ProcessObservations() -> void
{
  // If we don't have at least one factor in the graph we skip adding
  if (!initialised_) {
    return;
  }
  ProcessTagObservations();
  ProcessCornersObservations();
}

auto Estimator::ProcessTagObservations() -> void
{
  /*
  bearing_range_factornst auto odom_history = interpolator_.GetInternalBuffer();

  while (!tag_observations_.empty()) {
    const auto obs = tag_observations_.front();
    tag_observations_.pop();

    if (obs.timestamp < odom_history.front().first || obs.timestamp > odom_history.back().first) {
      // If this observation is before our first odom or past our last, then throw it away
      continue;
    } else {
      // In the middle of our existing graph
      const auto base_to_tag = obs.base_to_camera + obs.camera_to_tag;  // TODO Check ordering
      const auto obs_key = ToPoseKey(obs.timestamp);

      const auto landmark_key = L(obs.tag_id);
      const auto trans = base_to_tag.Translation().ToTranslation2d();
      const auto range = trans.Norm().value();
      const auto bearing = gtsam::Rot2::atan2(trans.Y().value(), trans.X().value());

      const auto noise = gtsam::noiseModel::Diagonal::Sigmas(
        gtsam::Vector2{obs.bearing_uncertainty.value(), obs.range_uncertainty.value()});
      const auto bearing_range_factor =
        BearingRangeFactor<Pose2, Point2>(obs_key, landmark_key, bearing, range, noise);
      graph_.add(bearing_range_factor);
      if (
        !std::ranges::contains(values_.keys(), landmark_key) &&
        !smoother_.getISAM2().valueExists(landmark_key)) {
        values_.insert(landmark_key, Point2());
      }
      timestamps_[landmark_key] = obs.timestamp.value();

      if (!std::ranges::contains(floating_tags_, obs.tag_id)) {
        const auto tag = field_.GetTagPose(obs.tag_id);
        if (!tag) {
          continue;
        }

        graph_.addPrior(
          landmark_key, Point2(tag->X().value(), tag->Y().value()),
          gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2{0.0001, 0.0001}));
        if (
          !std::ranges::contains(values_.keys(), landmark_key) &&
          !smoother_.getISAM2().valueExists(landmark_key)) {
          values_.insert(landmark_key, Point2(tag->X().value(), tag->Y().value()));
        }
      }
      AddOdomForObservation(obs.timestamp);
    }
  }
  */
}

auto Estimator::ProcessCornersObservations() -> void
{
  /*const auto odom_history = interpolator_.GetInternalBuffer();

  while (!corners_observations_.empty()) {
    const auto obs = corners_observations_.front();
    corners_observations_.pop();

    if (obs.timestamp < odom_history.front().first || obs.timestamp > odom_history.back().first) {
      // If this observation is before our first odom or past our last, then throw it away
      continue;
    } else {
      const auto base_noise = gtsam::noiseModel::Isotropic::Sigma(2, obs.pixel_uncertainty);
      const auto huber = gtsam::noiseModel::mEstimator::Huber::Create(1.345);
      const auto corner_noise = gtsam::noiseModel::Robust::Create(huber, base_noise);
      const auto obs_key = ToPoseKey(obs.timestamp);

      if (!std::ranges::contains(floating_tags_, obs.tag_id)) {
        // In the middle of our existing graph
        const auto tag = field_.GetTagPose(obs.tag_id);
        if (!tag) {
          continue;
        }

        for (const auto & [image_corner, field_corner] :
             std::views::zip(obs.corners, ApriltagCorners(*tag))) {
          const auto factor = gtsam::PlanarProjectionFactor1(
            obs_key, field_corner, ToGtsam(image_corner), ToGtsam(obs.base_to_camera),
            ToGtsam(obs.camera_calibration), corner_noise);
          graph_.add(factor);
        }
        has_seen_fixed_tag_ = true;
      } else {
        // Floating tag
        // Don't add unless we have seen a fixed tag first, otherwise
        // the result will be unconstrained
        if (!has_seen_fixed_tag_) {
          continue;
        }
        for (const auto & [idx, image_corner] : std::views::enumerate(obs.corners)) {
          const auto corner_key = C(obs.tag_id * 10 + idx);
          const auto factor = gtsam::PlanarProjectionFactor2(
            obs_key, corner_key, ToGtsam(image_corner), ToGtsam(obs.base_to_camera),
            ToGtsam(obs.camera_calibration), corner_noise);
          graph_.add(factor);
          timestamps_[corner_key] = obs.timestamp.value();
        }
        if (!seen_floating_tags_.contains(obs.tag_id)) {
          // First time with this tag, so add range factors to constrain the corners
          for (auto i = 0; i < 4; i++) {
            const auto c1 = C(obs.tag_id * 10 + i);
            const auto c2 = C(obs.tag_id * 10 + (i + 1) % 4);
            const auto factor = gtsam::RangeFactor<Point3, Point3>(
              c1, c2, wpi::units::inch_t(6.5).value(),
              gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector1{0.001}));
            graph_.add(factor);
            values_.insert(c1, Point3());
          }
          seen_floating_tags_.insert(obs.tag_id);
        }
      }

      AddOdomForObservation(obs.timestamp);
    }
  }*/
}

auto Estimator::AddOdomForObservation(wpi::units::second_t timestamp) -> void
{
  /*const auto obs_key = ToPoseKey(timestamp);
  const auto odom_history = interpolator_.GetInternalBuffer();
  if (
    !std::ranges::contains(values_.keys(), obs_key) && !smoother_.getISAM2().valueExists(obs_key)) {
    const auto odom = interpolator_.Sample(timestamp);
    const auto next_sample = std::upper_bound(
      odom_history.begin(), odom_history.end(), std::pair(timestamp, Pose2d()),
      [](auto lhs, auto rhs) { return lhs.first < rhs.first; });
    const auto prev_sample = next_sample - 1;

    const auto delta = *odom - prev_sample->second;
    const auto prev_key = ToPoseKey(prev_sample->first);
    graph_.add(BetweenFactor<Pose2>(prev_key, obs_key, ToGtsam(delta), odometry_noise_));
    const auto delta_to_current = odom_history.back().second - *odom;
    values_.insert(obs_key, ToGtsam(estimated_pose_ + delta_to_current));
    timestamps_[obs_key] = timestamp.value();
  }
  */
}
}  // namespace gtsam_apriltag
