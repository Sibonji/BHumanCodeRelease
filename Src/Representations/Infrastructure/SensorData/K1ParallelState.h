#pragma once

#include "Math/Eigen.h"
#include "RobotParts/Joints.h"
#include <array>

/** One synchronized K1 walk sample. q and dq are in canonical parallel motor order, without the waist. */
STREAMABLE(K1ParallelState,
{
  using Motors = std::array<float COMMA 22>;

  static constexpr size_t motor(Joints::Joint j) // Only physical K1 joints, not waistYaw.
  {
    return static_cast<size_t>(j < Joints::waistYaw ? j : j - 1);
  }

  static constexpr Joints::Joint joint(size_t m)
  {
    return static_cast<Joints::Joint>(m < Joints::waistYaw ? m : m + 1);
  },

  (Motors)({}) q,
  (Motors)({}) dq,
  (Vector3f)(Vector3f::Zero()) gyro,
  (Vector3f)(0.f, 0.f, -1.f) gravity,
});
