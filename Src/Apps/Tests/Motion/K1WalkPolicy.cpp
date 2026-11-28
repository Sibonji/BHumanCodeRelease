#include "Modules/MotionControl/WalkingEngine/K1WalkPolicy.h"
#include "Modules/Infrastructure/BoosterProvider/K1LowState.h"
#include "Math/Pose2f.h"
#include "Representations/Configuration/JointLimits.h"
#include "Tools/Motion/MotionUtilities.h"
#include <CompiledNN2ONNX/CompiledNN.h>
#include <gtest/gtest.h>

namespace
{
  struct Encoder
  {
    float position = 0.f, velocity = 0.f;
    bool disconnected = false;
    float q() const { return position; }
    float dq() const { return velocity; }
    bool lost() const { return disconnected; }
  };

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

TEST_F(ParallelWalk, NativeLowStateAndThreeTicksMatchBoosterStudioDeploy)
{
  // Reference: policy_core.{projected_gravity,observation,policy_targets}, shipped policy.onnx, CPU ORT.
  const K1WalkPolicy::Motors home{0, 0, 0, -1.4f, 0, -.4f, 0, 1.4f, 0, .4f, -.4f, 0, 0, .8f, .334f, .317f, -.4f, 0, 0, .8f, .334f, .317f};
  std::array<Encoder, 22> encoders;
  std::array<Joints::Joint, 22> mapping;
  for(size_t i = 0; i < home.size(); ++i)
  {
    const size_t slot = home.size() - 1 - i; // deliberately permuted SDK slots
    mapping[slot] = K1ParallelState::joint(i);
    encoders[slot] = {home[i] + .006f * (static_cast<float>(i) - 10.f), .12f * (static_cast<float>(i) - 7.f)};
  }
  const auto feedback = decodeK1ParallelState(encoders, mapping, {.1f, -.2f, .3f}, {.12f, -.17f, .7f});
  ASSERT_TRUE(feedback.has_value());
  policy.beginTransition(feedback->q, K1WalkPolicy::Space::parallelWalk, true, 3);
  const Pose2f commands[] = {{.45f, 200.f, -160.f}, {-.25f, -300.f, 90.f}, {}};
  const K1WalkPolicy::Motors expected[] =
  {
    {.0753073f, .1298153f, -.1464385f, .2120224f, .0262697f, -.0735854f, -.2000692f, .0210091f, -.0256311f, -.0231392f, -.0465987f, .4046131f, .2271952f, .0294974f, -.0169969f, -.0238105f, -.0537550f, -.3556461f, .0895232f, -1.3163296f, .6831933f, .0366880f},
    {.1120473f, .1860456f, .0266641f, .2698182f, -.0057434f, -.0970376f, -.5851873f, -.0290992f, .0364891f, .0463959f, .1951519f, .2913427f, .8640608f, .3309603f, -.0132022f, -.3473431f, -.3306153f, -.3640929f, .5321358f, -1.5391831f, .4002223f, -.4087700f},
    {.0635572f, .1744833f, -.1530789f, .3174030f, .0115956f, -.0954749f, -.4405427f, -.0135931f, .0559939f, .0713268f, .2086491f, .2930533f, 1.0143241f, .3992929f, .0274519f, -.3414720f, -.0981893f, -.3575463f, .3271576f, -1.5353302f, .6154940f, -.3571973f}
  };
  for(size_t t = 0; t < std::size(expected); ++t)
  {
    policy.infer(network, *feedback, commands[t]);
    for(size_t i = 0; i < home.size(); ++i)
    {
      EXPECT_NEAR(network.input(0)[50 + i], t ? expected[t - 1][i] : 0.f, 2e-4f);
      EXPECT_NEAR(network.output(0)[i], expected[t][i], 2e-4f) << "tick " << t << ", motor " << i;
    }
    if(t == 0)
    {
      JointLimits limits;
      limits.limits.fill(Rangea(-2.f, 2.f));
      JointRequest walk;
      policy.writeRequest(JointAngles(), limits, false, .8f, walk);
      EXPECT_NEAR(walk.angles[Joints::lHipPitch], .8f * home[10] + .2f * -.40992553f, 2e-5f);
    }
  }
}

GTEST_TEST(ParallelFeedback, RejectsIncompleteOrInvalidSdkSnapshot)
{
  std::array<Encoder, 22> encoders;
  std::array<Joints::Joint, 22> mapping;
  for(size_t m = 0; m < mapping.size(); ++m)
    mapping[m] = K1ParallelState::joint(m);
  EXPECT_FALSE(decodeK1ParallelState(std::span(encoders).first(21), mapping, {}, {}));
  encoders[14].disconnected = true;
  EXPECT_FALSE(decodeK1ParallelState(encoders, mapping, {}, {}));
  encoders[14].disconnected = false;
  encoders[21].velocity = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(decodeK1ParallelState(encoders, mapping, {}, {}));
  encoders[21].velocity = 0.f;
  mapping[15] = mapping[14];
  EXPECT_FALSE(decodeK1ParallelState(encoders, mapping, {}, {}));
}

TEST_F(ParallelWalk, KickToWalkBlendsOnlySharedCoordinates)
{
  JointAngles serial;
  serial.angles[Joints::lAnklePitch] = serial.angles[Joints::rAnklePitch] = -.4f;
  const auto observed = policy.serialPose(serial);
  policy.beginTransition(observed, K1WalkPolicy::Space::serialKick, true, 3);
  auto target = observed;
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

  const auto parallel = policy.fromSerial(serial, Vector3f::Zero(), {0, 0, -1});
  policy.beginTransition(parallel.q, K1WalkPolicy::Space::parallelWalk, false, 3);
  EXPECT_FLOAT_EQ(policy.transitionStart()[10], target[10]);
  EXPECT_NEAR(policy.transitionStart()[14], .3343603f, 2e-6f); // not the previous serial command
  policy.infer(network, parallel, {});
  K1WalkPolicy::Motors raw;
  std::copy_n(network.output(0).data(), raw.size(), raw.begin());
  for(size_t m = 0; m < raw.size(); ++m)
    EXPECT_EQ(network.input(0)[50 + m], 0.f);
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
  policy.infer(network, parallel, {});
  for(size_t m = 0; m < raw.size(); ++m)
    EXPECT_EQ(network.input(0)[50 + m], raw[m]); // the blended kick target must not leak into the observation
}

TEST_F(ParallelWalk, WalkToKickHoldsFilteredHipsAndMeasuredSerialAnkles)
{
  JointAngles serial;
  serial.angles[Joints::lAnklePitch] = -.4f;
  const auto feedback = policy.fromSerial(serial, Vector3f::Zero(), {0, 0, -1});
  policy.beginTransition(feedback.q, K1WalkPolicy::Space::parallelWalk, true, 0);
  policy.infer(network, feedback, {0.f, 1000.f, 0.f});
  JointRequest walk, kick;
  walk.angles.fill(JointAngles::ignore);
  kick.angles.fill(JointAngles::ignore);
  JointLimits limits;
  limits.limits.fill(Rangea(-2.f, 2.f));
  policy.writeRequest(serial, limits, false, .8f, walk);
  const auto observed = policy.serialPose(serial);
  policy.beginTransition(observed, K1WalkPolicy::Space::serialKick, false, 3);
  policy.setKickTarget(observed);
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
