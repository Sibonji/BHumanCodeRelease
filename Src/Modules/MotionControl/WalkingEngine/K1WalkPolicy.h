#pragma once

#include "MathBase/Eigen.h"
#include "RobotParts/Joints.h"
#include <array>
#include <optional>

namespace NeuralNetworkONNX { class CompiledNN; }
struct JointAngles;
struct JointLimits;
struct JointRequest;

/** Persistent state of the parallel walk / serial kick controller. All public vectors are in SDK order. */
class K1WalkPolicy
{
public:
  using Motors = std::array<float, 22>;
  enum class Space { parallelWalk, serialKick };
  struct Feedback { Motors q, dq; };

  static constexpr Joints::Joint joint(size_t motor)
  {
    return static_cast<Joints::Joint>(motor < Joints::waistYaw ? motor : motor + 1);
  }
  static constexpr size_t motor(Joints::Joint j) // Only for physical K1 joints (not waistYaw).
  {
    return static_cast<size_t>(j < Joints::waistYaw ? j : j - 1);
  }

  void configure(NeuralNetworkONNX::CompiledNN& policy);
  Feedback measure(const JointAngles& serial, Space space) const;
  void beginTransition(const Motors& measured, Space space, bool freshEntry, unsigned blendTicks);
  const Motors& transitionStart() const { return transitionPose; }

  void infer(NeuralNetworkONNX::CompiledNN& policy, const Feedback& measured, const Vector3f& gyro,
             const Vector3f& gravity, const Vector3f& velocityCommand);
  void setKickTarget(const Motors& serial);
  void writeRequest(const JointAngles& measured, const JointLimits& limits, bool kicking, float emaHistoryWeight, JointRequest& request);

private:
  std::array<size_t, 22> modelToMotor{}, motorToModel{};
  Motors home{}, scale{}, kp{}, kd{}, previousAction{};
  std::optional<Motors> lastTarget22; /**< Last blended 50 Hz target, in the active policy's space. */
  Motors filteredTargets{}, transitionPose{};
  unsigned transitionTick = 0, transitionBlendTicks = 0;

  void seedFromPose(const Motors& parallel);
  bool transitionTarget(const Motors& target);
};
