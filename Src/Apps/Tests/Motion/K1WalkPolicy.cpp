#include "Modules/MotionControl/WalkingEngine/K1WalkPolicy.h"
#include "Representations/Configuration/JointLimits.h"
#include "Tools/Motion/MotionUtilities.h"
#include <CompiledNN2ONNX/CompiledNN.h>
#include <gtest/gtest.h>

namespace
{
  class ParallelWalk : public ::testing::Test
  {
  protected:
    NeuralNetworkONNX::CompiledNN network;
    K1WalkPolicy policy;

    void SetUp() override
    {
      network.compile(NeuralNetworkONNX::Model(std::string(File::getBHDir()) + "/Config/NeuralNets/Walk/k1_parallel_velocity_model_29999.onnx"));
      policy.configure(network);
    }
  };
}

TEST_F(ParallelWalk, TwoTicksMatchWalkCore)
{
  // walk_core.WalkModel.seed_from_pose and two infer calls on the shipped model.
  K1WalkPolicy::Feedback feedback{{0, 0, 0, -1.4f, 0, -.4f, 0, 1.4f, 0, .4f, -.4f, 0, 0, .8f, .334f, .317f, -.4f, 0, 0, .8f, .334f, .317f}, {}};
  for(int i = 0; i < 22; ++i)
  {
    feedback.q[i] += .006f * static_cast<float>(i - 10);
    feedback.dq[i] = .12f * static_cast<float>(i - 7);
  }
  policy.beginTransition(feedback.q, K1WalkPolicy::Space::parallelWalk, true, 0);
  const K1WalkPolicy::Motors expected[] =
  {
    {.0377074f, .1161487f, -.2107292f, .2119400f, -.0995865f, -.1367616f, -.1537379f, -.0950575f, -.0878917f, -.0265083f, .0629287f, .2575756f, .1075468f, .2954730f, -.5267929f, -.5005737f, .3336911f, -.0974685f, .1952202f, -.6561497f, -.7692779f, -1.1156706f},
    {.0612461f, .1477066f, -.1179682f, .3848849f, -.1238169f, -.1407834f, -.2761254f, -.1666581f, -.1362056f, .0352310f, -.1851300f, .1358179f, .4349115f, .6313792f, -.3927599f, -.4748918f, .7508051f, -.3031035f, .0157011f, -.4264811f, -1.4023305f, -2.0864320f}
  };
  for(const auto& tick : expected)
  {
    policy.infer(network, feedback, {.1f, -.2f, .3f}, {.06f, -.08f, -.9949874f}, {.37f, -.16f, .45f});
    for(size_t i = 0; i < tick.size(); ++i)
      EXPECT_NEAR(network.output(0)[i], tick[i], 2e-4f) << "motor " << i;
  }
}

TEST_F(ParallelWalk, KickToWalkBlendsOnlySharedCoordinates)
{
  JointAngles serial;
  serial.angles[Joints::lAnklePitch] = serial.angles[Joints::rAnklePitch] = -.4f;
  const auto observed = policy.measure(serial, K1WalkPolicy::Space::serialKick);
  policy.beginTransition(observed.q, K1WalkPolicy::Space::serialKick, true, 3);
  auto target = observed.q;
  target[10] = -.6f; // left hip pitch
  target[14] = -.8f; // serial left ankle pitch
  JointLimits limits;
  limits.limits.fill(Rangea(-2.f, 2.f));
  for(int tick = 0; tick <= 3; ++tick)
  {
    JointRequest kick;
    kick.angles.fill(JointAngles::ignore);
    policy.setKickTarget(target);
    policy.writeRequest(serial, limits, true, .8f, kick);
    EXPECT_NEAR(kick.angles[Joints::lHipPitch], -.2f * static_cast<float>(tick), 1e-6f);
    EXPECT_FALSE(kick.hasGainOverride(Joints::lHipPitch));
    EXPECT_FALSE(kick.hasGainOverride(Joints::lAnklePitch));
  }

  const auto parallel = policy.measure(serial, K1WalkPolicy::Space::parallelWalk);
  policy.beginTransition(parallel.q, K1WalkPolicy::Space::parallelWalk, false, 3);
  EXPECT_FLOAT_EQ(policy.transitionStart()[10], target[10]);
  EXPECT_NEAR(policy.transitionStart()[14], .3343603f, 2e-6f); // not the previous serial command
  policy.infer(network, parallel, Vector3f::Zero(), {0, 0, -1}, Vector3f::Zero());
  for(float expected : {-.12f, -.216f}) // two 500 Hz motor frames, one 50 Hz target
  {
    JointRequest walk;
    walk.angles.fill(JointAngles::ignore);
    walk.angles[Joints::headYaw] = .25f;
    walk.angles[Joints::lShoulderPitch] = .5f;
    policy.writeRequest(serial, limits, false, .8f, walk);
    EXPECT_NEAR(walk.angles[Joints::lHipPitch], expected, 1e-6f);
    EXPECT_FLOAT_EQ(walk.kp[Joints::lHipPitch], 80.f);
    EXPECT_FLOAT_EQ(walk.kd[Joints::rShoulderPitch], 1.f);
    EXPECT_NEAR(walk.angles[Joints::lAnklePitch], -.4f, 2e-6f);
    EXPECT_NEAR(walk.kp[Joints::lAnklePitch], 25.f * (.7869380f * .7869380f + .7784658f * .7784658f), 5e-5f);
    EXPECT_FLOAT_EQ(walk.angles[Joints::waistYaw], 0.f);
    EXPECT_FLOAT_EQ(walk.angles[Joints::headYaw], .25f);
    EXPECT_FLOAT_EQ(walk.angles[Joints::lShoulderPitch], .5f);
    EXPECT_FALSE(walk.hasGainOverride(Joints::lShoulderPitch));
    EXPECT_EQ(walk.angles[Joints::lElbowYaw], JointAngles::ignore);
  }
}

TEST_F(ParallelWalk, WalkToKickHoldsFilteredHipsAndMeasuredSerialAnkles)
{
  JointAngles serial;
  serial.angles[Joints::lAnklePitch] = -.4f;
  const auto feedback = policy.measure(serial, K1WalkPolicy::Space::parallelWalk);
  policy.beginTransition(feedback.q, K1WalkPolicy::Space::parallelWalk, true, 0);
  policy.infer(network, feedback, Vector3f::Zero(), {0, 0, -1}, {1.f, 0.f, 0.f});
  JointRequest walk, kick;
  walk.angles.fill(JointAngles::ignore);
  kick.angles.fill(JointAngles::ignore);
  JointLimits limits;
  limits.limits.fill(Rangea(-2.f, 2.f));
  policy.writeRequest(serial, limits, false, .8f, walk);
  const auto observed = policy.measure(serial, K1WalkPolicy::Space::serialKick);
  policy.beginTransition(observed.q, K1WalkPolicy::Space::serialKick, false, 3);
  policy.setKickTarget(observed.q);
  policy.writeRequest(serial, limits, true, .8f, kick);
  EXPECT_FLOAT_EQ(kick.angles[Joints::lHipPitch], walk.angles[Joints::lHipPitch]);
  EXPECT_FLOAT_EQ(kick.angles[Joints::lAnklePitch], -.4f);
  EXPECT_FALSE(kick.hasGainOverride(Joints::lAnklePitch));
}

GTEST_TEST(JointGainOverrides, FollowOnlyCopiedJoints)
{
  JointRequest source, target;
  source.angles.fill(JointAngles::ignore);
  source.angles[Joints::lHipPitch] = -.2f;
  source.kp[Joints::lHipPitch] = 80.f;
  source.kd[Joints::lHipPitch] = 4.f;
  target.kp[Joints::lElbowPitch] = 10.f;
  target.kd[Joints::lElbowPitch] = 1.f;
  MotionUtilities::copy(source, target, Joints::firstArmJoint, Joints::numOfJoints);
  EXPECT_FLOAT_EQ(target.kp[Joints::lHipPitch], 80.f);
  EXPECT_FLOAT_EQ(target.kp[Joints::lElbowPitch], 10.f);
  EXPECT_FALSE(target.hasGainOverride(Joints::headPitch));
  JointRequest kick;
  kick.angles[Joints::lHipPitch] = .1f;
  MotionUtilities::copy(kick, target, Joints::lHipPitch, Joints::lHipRoll);
  EXPECT_FALSE(target.hasGainOverride(Joints::lHipPitch));
}
