#include "K1WalkPolicy.h"
#include "Math/Pose2f.h"
#include "Representations/Configuration/JointLimits.h"
#include "Representations/Infrastructure/JointRequest.h"
#include "Tools/Motion/K1ParallelAnkle.h"
#include <CompiledNN2ONNX/CompiledNN.h>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace
{
  constexpr std::array<const char*, 22> motorNames =
  {
    "Head_Yaw", "Head_Pitch", "Left_Shoulder_Pitch", "Left_Shoulder_Roll", "Left_Elbow_Pitch", "Left_Elbow_Yaw",
    "Right_Shoulder_Pitch", "Right_Shoulder_Roll", "Right_Elbow_Pitch", "Right_Elbow_Yaw",
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw", "Left_Knee_Pitch", "Left_Ankle_A", "Left_Ankle_B",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw", "Right_Knee_Pitch", "Right_Ankle_A", "Right_Ankle_B"
  };
  static_assert(Joints::numOfJoints == motorNames.size() + 1 && Joints::waistYaw == 10);

  std::array<std::string, 22> fields(const NeuralNetworkONNX::CompiledNN& policy, const char* key)
  {
    std::array<std::string, 22> result;
    std::istringstream csv(policy.getMetadata(key).value_or(""));
    for(auto& field : result)
      if(!std::getline(csv, field, ',') || field.empty())
        throw std::runtime_error(std::string("K1 walk: missing or incomplete ") + key);
    if(!csv.eof())
      throw std::runtime_error(std::string("K1 walk: excess fields in ") + key);
    return result;
  }

  float measuredOr(Angle value, float fallback)
  {
    return std::isfinite(value) && value != JointAngles::off && value != JointAngles::ignore ? static_cast<float>(value) : fallback;
  }

  bool sharedBodyMotor(size_t m)
  {
    const auto j = K1ParallelState::joint(m);
    return j >= Joints::firstArmJoint && j != Joints::lAnklePitch && j != Joints::lAnkleRoll && j != Joints::rAnklePitch && j != Joints::rAnkleRoll;
  }
}

void K1WalkPolicy::configure(NeuralNetworkONNX::CompiledNN& policy)
{
  if(policy.numOfInputs() != 1 || policy.input(0).rank() != 1 || policy.input(0).dims(0) != 75 || policy.input(0).size() != 75 ||
     policy.numOfOutputs() != 1 || policy.output(0).rank() != 1 || policy.output(0).dims(0) != 22 || policy.output(0).size() != 22 ||
     policy.getMetadata("observation_names") != "base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command")
    throw std::runtime_error("K1 walk: incompatible observation or action layout");

  const auto names = fields(policy, "joint_names");
  motorToModel.fill(names.size());
  for(size_t i = 0; i < names.size(); ++i)
  {
    const auto it = std::find(motorNames.begin(), motorNames.end(), names[i]);
    if(it == motorNames.end())
      throw std::runtime_error("K1 walk: unknown joint " + names[i]);
    const auto m = static_cast<size_t>(it - motorNames.begin());
    if(motorToModel[m] != names.size())
      throw std::runtime_error("K1 walk: duplicate joint " + names[i]);
    modelToMotor[i] = m;
    motorToModel[m] = i;
  }
  auto read = [&](const char* key, Motors& values, bool gains = false)
  {
    const auto csv = fields(policy, key);
    for(size_t m = 0; m < values.size(); ++m)
    {
      std::istringstream field(csv[motorToModel[m]]);
      field.imbue(std::locale::classic());
      if(!(field >> values[m]) || !field.eof() || !std::isfinite(values[m]) || (gains && values[m] < 0.f))
        throw std::runtime_error(std::string("K1 walk: invalid ") + key + " for " + motorNames[m]);
    }
  };
  read("default_joint_pos", home);
  read("action_scale", scale);
  read("joint_stiffness", kp, true);
  read("joint_damping", kd, true);

  // Warm up as in the deploy controller: home, upright gravity, zero velocity/action/command.
  K1ParallelState standing;
  standing.q = home;
  beginTransition(home, Space::parallelWalk, true, 0);
  infer(policy, standing, Pose2f());
  lastTarget22.reset();
  previousAction.fill(0.f);
}

K1WalkPolicy::Motors K1WalkPolicy::serialPose(const JointAngles& serial)
{
  Motors pose;
  for(size_t m = 0; m < pose.size(); ++m)
    pose[m] = measuredOr(serial.angles[K1ParallelState::joint(m)], 0.f);
  return pose;
}

K1ParallelState K1WalkPolicy::fromSerial(const JointAngles& serial, const Vector3f& gyro, const Vector3f& gravity) const
{
  K1ParallelState result;
  result.q = serialPose(serial);
  result.gyro = gyro;
  result.gravity = gravity;
  for(size_t m = 0; m < result.dq.size(); ++m)
    result.dq[m] = measuredOr(serial.velocity[K1ParallelState::joint(m)], 0.f);
  for(const auto pitch : {Joints::lAnklePitch, Joints::rAnklePitch})
  {
    const size_t m = K1ParallelState::motor(pitch);
    const auto state = K1ParallelAnkle::serialToParallel({result.q[m], result.q[m + 1]}, {result.dq[m], result.dq[m + 1]}, pitch == Joints::lAnklePitch ? 1 : -1);
    for(int axis = 0; axis < 2; ++axis)
    {
      result.q[m + axis] = state ? state->linkage.q[axis] : home[m + axis];
      result.dq[m + axis] = state ? state->velocity[axis] : 0.f;
    }
  }
  return result;
}

void K1WalkPolicy::beginTransition(const Motors& measured, Space space, bool freshEntry, unsigned blendTicks)
{
  if(freshEntry)
    lastTarget22.reset();
  transitionPose = measured;
  if(lastTarget22)
    for(size_t m = 2; m < measured.size(); ++m)
      if(sharedBodyMotor(m))
        transitionPose[m] = (*lastTarget22)[m];
  if(freshEntry || space == Space::parallelWalk)
    filteredTargets = measured;
  if(space == Space::parallelWalk)
    previousAction.fill(0.f); // Matches deploy/start, including re-entry after a serial kick.
  transitionTick = 0;
  transitionBlendTicks = freshEntry && space == Space::parallelWalk ? 0 : blendTicks;
  lastTarget22 = transitionPose;
}

bool K1WalkPolicy::transitionTarget(const Motors& target)
{
  lastTarget22 = target;
  if(transitionTick >= transitionBlendTicks)
    return false;
  const float fraction = static_cast<float>(transitionTick++) / static_cast<float>(transitionBlendTicks);
  for(size_t m = 0; m < target.size(); ++m)
    (*lastTarget22)[m] = transitionPose[m] + fraction * (target[m] - transitionPose[m]);
  return true;
}

void K1WalkPolicy::infer(NeuralNetworkONNX::CompiledNN& policy, const K1ParallelState& measured, const Pose2f& speed)
{
  float* input = policy.input(0).data();
  std::copy_n(measured.gyro.data(), 3, input);
  std::copy_n(measured.gravity.data(), 3, input + 3);
  for(size_t i = 0; i < modelToMotor.size(); ++i)
  {
    const size_t m = modelToMotor[i];
    input[6 + i] = measured.q[m] - home[m];
    input[28 + i] = measured.dq[m];
    input[50 + i] = previousAction[m];
  }
  input[72] = speed.translation.x() * .001f;
  input[73] = speed.translation.y() * .001f;
  input[74] = speed.rotation;
  if(!std::all_of(input, input + 75, [](float x) { return std::isfinite(x); }))
    return; // Hold the last target in this coordinate space on incomplete feedback.
  policy.apply();
  const float* action = policy.output(0).data();
  Motors targets;
  for(size_t m = 0; m < targets.size(); ++m)
  {
    targets[m] = home[m] + scale[m] * action[motorToModel[m]];
    if(!std::isfinite(targets[m]))
      return;
  }
  // Feedback is the raw ONNX output, never the commanded pose (even during a kick handoff).
  for(size_t m = 0; m < targets.size(); ++m)
    previousAction[m] = action[motorToModel[m]];
  transitionTarget(targets);
}

void K1WalkPolicy::setKickTarget(const Motors& serial)
{
  if(transitionTarget(serial) && transitionTick == 1)
  {
    // The bridge holds the last *applied* shared targets for the first serial frame.
    // The parallel ankle filter values must never be sent as serial pitch and roll.
    for(size_t m = 2; m < serial.size(); ++m)
      if(sharedBodyMotor(m))
        (*lastTarget22)[m] = filteredTargets[m];
  }
}

void K1WalkPolicy::writeRequest(const JointAngles& measured, const JointLimits& limits, bool kicking, float emaHistoryWeight, JointRequest& request, bool sendParallel)
{
  request.k1ParallelAnkles.reset();
  if(sendParallel && !kicking)
    request.k1ParallelAnkles.emplace();
  ASSERT(lastTarget22.has_value());
  const bool leftArmFree = request.angles[Joints::lShoulderPitch] == JointAngles::ignore;
  const bool rightArmFree = request.angles[Joints::rShoulderPitch] == JointAngles::ignore;
  request.angles[Joints::waistYaw] = 0_deg;
  for(size_t m = 2; m < filteredTargets.size(); ++m)
  {
    const auto j = K1ParallelState::joint(m);
    const float target = (*lastTarget22)[m];
    filteredTargets[m] = kicking ? target : emaHistoryWeight * filteredTargets[m] + (1.f - emaHistoryWeight) * target;
    if((j < Joints::firstRightArmJoint && !leftArmFree) || (j >= Joints::firstRightArmJoint && j < Joints::firstNoneArmJoint && !rightArmFree))
      continue;
    request.angles[j] = filteredTargets[m];
    request.stiffnessData.stiffnesses[j] = 100;
    request.kp[j] = kicking ? -1.f : kp[m];
    request.kd[j] = kicking ? -1.f : kd[m];
  }
  if(!kicking)
    for(const auto pitch : {Joints::lAnklePitch, Joints::rAnklePitch})
    {
      const size_t m = K1ParallelState::motor(pitch);
      const Vector2f pos(measuredOr(measured.angles[pitch], 0.f), measuredOr(measured.angles[pitch + 1], 0.f));
      const Vector2f vel(measuredOr(measured.velocity[pitch], 0.f), measuredOr(measured.velocity[pitch + 1], 0.f));
      const auto command = K1ParallelAnkle::parallelToSerialCommand(pos, vel, {filteredTargets[m], filteredTargets[m + 1]},
                                                                    {kp[m], kp[m + 1]}, {kd[m], kd[m + 1]}, pitch == Joints::lAnklePitch ? 1 : -1);
      // Outside the linkage workspace hold the measured serial pose with the configured serial gains.
      for(int axis = 0; axis < 2; ++axis)
      {
        const auto j = K1ParallelState::joint(m + axis);
        if(auto& parallel = request.k1ParallelAnkles)
        {
          const size_t slot = (pitch == Joints::lAnklePitch ? 0 : 2) + axis;
          parallel->q[slot] = filteredTargets[m + axis];
          parallel->kp[slot] = kp[m + axis];
          parallel->kd[slot] = kd[m + axis];
        }
        request.angles[j] = limits.limits[j].limit(command ? command->target[axis] : pos[axis]);
        request.kp[j] = command ? command->kp[axis] : -1.f;
        request.kd[j] = command ? command->kd[axis] : -1.f;
      }
    }
}
