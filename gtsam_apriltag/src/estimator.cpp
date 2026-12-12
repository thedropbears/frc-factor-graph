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

#include <wpi/math/geometry/Pose3d.hpp>

#include <gtsam/geometry/Point2.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/PlanarGyroFactor.h>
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
using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::C;
using gtsam::symbol_shorthand::L;

namespace gtsam_apriltag
{
Estimator::Estimator(const wpi::fields::Field & field, wpi::units::second_t window_size)
: field_(field),
  field_limits_(
    FieldLimits{
      -field.GetOrigin().X().value(),
      field.GetLength().value() - field.GetOrigin().X().value(),
      -field.GetOrigin().Y().value(),
      field.GetWidth().value() - field.GetOrigin().Y().value(),
    }),
  interpolator_(wpi::math::TimeInterpolatableBuffer<Pose2d>(window_size)),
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

auto Estimator::Reset(const wpi::math::Pose2d & pose, const wpi::units::second_t timestamp) -> void
{
  // Make a new instance of the smoother
  smoother_ = IncrementalFixedLagSmoother(smoother_.smootherLag(), smoother_.params());
  timestamps_.clear();
  graph_.resize(0);
  values_.clear();
  interpolator_.Clear();

  initialised_ = true;
  has_seen_fixed_tag_ = false;

  const gtsam::Vector3 sigmas{0.5, 0.5, 0.5};
  const auto pose_key = ToPoseKey(timestamp);
  const auto bias_key = ToBiasKey(timestamp);

  graph_.addPrior(pose_key, ToGtsam(pose), gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  values_.insert(pose_key, ToGtsam(pose));
  graph_.addPrior(bias_key, 0.0, Diagonal::Sigmas(Vector1(1)));
  values_.insert(bias_key, 0.0);
  timestamps_[pose_key] = timestamp.value();
  timestamps_[bias_key] = timestamp.value();

  previous_pose_key_ = pose_key;
  previous_bias_key_ = bias_key;

  previous_odom_ = pose;
  estimated_pose_ = previous_odom_;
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
  const Rotation2d & imu_delta, const Twist2d & robot_delta, const double dt,
  const wpi::units::second_t timestamp) -> Pose2d
{
  const auto pose_key = ToPoseKey(timestamp);
  const auto bias_key = ToBiasKey(timestamp);

  // If this is the first update, then we can't add between factors
  if (!initialised_) {
    return GetPose();
  }
  if (!smoother_.getISAM2().valueExists(pose_key)) {
    // Calculate a between factor for our new odometry
    const auto delta =
      Pose2::Expmap(gtsam::Vector3{robot_delta.dx(), robot_delta.dy(), robot_delta.dtheta()});

    graph_.add(BetweenFactor<Pose2>(previous_pose_key_, pose_key, delta, odometry_noise_));

    graph_.add(
      PlanarGyroFactor::FromRotation(
        previous_pose_key_, pose_key, bias_key, imu_params_, ToGtsam(imu_delta), dt));
    graph_.add(PlanarGyroBiasFactor(previous_bias_key_, bias_key, imu_params_));
    if (enforce_field_limits_) {
      graph_.add(Pose2BoundsFactor(
        pose_key, field_limits_.x_min, field_limits_.x_max, field_limits_.y_min,
        field_limits_.y_max, gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2{0.0001, 0.0001})));
    }

    previous_pose_key_ = pose_key;
    previous_bias_key_ = bias_key;
    previous_odom_ = previous_odom_ + robot_delta.Exp();

    values_.insert(pose_key, ToGtsam(GetPose() + robot_delta.Exp()));
    values_.insert(bias_key, 0.0);
  }
  timestamps_[pose_key] = timestamp.value();
  timestamps_[bias_key] = timestamp.value();

  // Process any observations now that we have the odom up to date
  interpolator_.AddSample(timestamp, previous_odom_);
  ProcessObservations();

  smoother_.update(graph_, values_, timestamps_);
  /*for (size_t i = 0; i < 2; ++i) {  // Optionally perform multiple iSAM2 iterations
    smoother_.update();
  }*/

  timestamps_.clear();
  graph_.resize(0);
  values_.clear();

  if (initialised_) {
    estimated_pose_ = ToWpi(smoother_.calculateEstimate<gtsam::Pose2>(pose_key));
  }

  initialised_ = true;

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
  const auto odom_history = interpolator_.GetInternalBuffer();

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
}

auto Estimator::ProcessCornersObservations() -> void
{
  const auto odom_history = interpolator_.GetInternalBuffer();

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
  }
}

auto Estimator::AddOdomForObservation(wpi::units::second_t timestamp) -> void
{
  const auto obs_key = ToPoseKey(timestamp);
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
}
}  // namespace gtsam_apriltag
