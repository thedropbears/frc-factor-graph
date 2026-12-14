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

#include <wpi/units/time.hpp>

#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose2.h>

#include <cstdint>

namespace frc_factor_graph
{
struct KeyTimestamp
{
  uint64_t key_idx;
  wpi::units::second_t timestamp;
  gtsam::Pose2 pose;
  gtsam::Vector3 vel;
};
}  // namespace frc_factor_graph
