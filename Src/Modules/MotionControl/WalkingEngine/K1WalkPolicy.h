#pragma once

#include "Representations/Infrastructure/SensorData/K1ParallelState.h"
#include <optional>

namespace NeuralNetworkONNX { class CompiledNN; }
struct JointAngles;
struct JointLimits;
struct JointRequest;
struct Pose2f;

/** Persistent state of the parallel walk / serial kick controller. All public vectors are in SDK order. */
class K1WalkPolicy
{
public:
  using Motors = K1ParallelState::Motors;
  enum class Space { parallelWalk, serialKick };

  void configure(NeuralNetworkONNX::CompiledNN& policy);
  static Motors serialPose(const JointAngles& serial);
  K1ParallelState fromSerial(const JointAngles& serial, const Vector3f& gyro, const Vector3f& gravity) const;
  void beginTransition(const Motors& measured, Space space, bool freshEntry, unsigned blendTicks);
  const Motors& transitionStart() const { return transitionPose; }

  /** speed is the B-Human body-frame request: translation in mm/s, rotation in rad/s. */
  void infer(NeuralNetworkONNX::CompiledNN& policy, const K1ParallelState& measured, const Pose2f& speed);
  void setKickTarget(const Motors& serial);
  void writeRequest(const JointAngles& measured, const JointLimits& limits, bool kicking, float emaHistoryWeight, JointRequest& request, bool sendParallel = false);

private:
  std::array<size_t, 22> modelToMotor{}, motorToModel{};
  Motors home{}, scale{}, kp{}, kd{}, previousAction{};
  std::optional<Motors> lastTarget22; /**< Last blended 50 Hz target, in the active policy's space. */
  Motors filteredTargets{}, transitionPose{};
  unsigned transitionTick = 0, transitionBlendTicks = 0;

  bool transitionTarget(const Motors& target);
};
