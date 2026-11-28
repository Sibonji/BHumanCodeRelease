#pragma once

#include "Representations/Infrastructure/SensorData/K1ParallelState.h"
#include <bitset>
#include <cmath>
#include <optional>
#include <span>

/** Decode the SDK's motor_state_parallel, not the calibrated serial angles used by other motions. */
template<typename Motors>
std::optional<K1ParallelState> decodeK1ParallelState(const Motors& motors, std::span<const Joints::Joint> jointMapping,
                                                    const std::array<float, 3>& gyro, const std::array<float, 3>& rpy)
{
  K1ParallelState sample;
  if(motors.size() != sample.q.size() || jointMapping.size() != motors.size())
    return std::nullopt;
  std::bitset<std::tuple_size_v<K1ParallelState::Motors>> seen;
  for(size_t i = 0; i < motors.size(); ++i)
  {
    const auto j = jointMapping[i];
    if(j == Joints::waistYaw || j >= Joints::numOfJoints)
      return std::nullopt;
    const size_t m = K1ParallelState::motor(j);
    if(seen[m] || motors[i].lost() || !std::isfinite(motors[i].q()) || !std::isfinite(motors[i].dq()))
      return std::nullopt;
    seen.set(m);
    sample.q[m] = motors[i].q();
    sample.dq[m] = motors[i].dq();
  }
  sample.gyro = Eigen::Map<const Vector3f>(gyro.data());
  if(!sample.gyro.allFinite() || !Eigen::Map<const Vector3f>(rpy.data()).allFinite())
    return std::nullopt;

  // policy_core.projected_gravity: body-frame world down; yaw cancels.
  const float cp = std::cos(rpy[1]);
  sample.gravity = {std::sin(rpy[1]), -cp * std::sin(rpy[0]), -cp * std::cos(rpy[0])};
  return sample;
}
