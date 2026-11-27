#include "Tools/Motion/K1ParallelAnkle.h"
#include <gtest/gtest.h>

GTEST_TEST(K1ParallelAnkle, StudioParity)
{
  // Golden rows from studio_ankle.py: linkage, parallel_packet and serial_command.
  // Unequal motor gains and nonzero velocities exercise the off-diagonal torque terms.
  struct Sample
  {
    Vector2f pose;
    int side;
    Vector2f q;
    float J[4]; // row-major
    Vector2f dq, target, kp, kd;
  };
  const Sample samples[] =
  {
    {{0, 0}, 1, {0, 0}, {-.8786605f, -.5642750f, -.8184456f, .4525135f}, {-.1200305f, -.3758968f}, {-.3867623f, -.2985271f}, {33.3680223f, 12.2602949f}, {1.3079268f, .4822211f}},
    {{0, 0}, -1, {0, 0}, {-.8786605f, .5642750f, -.8184456f, -.4525135f}, {-.4247390f, -.1315395f}, {-.3899911f, .2985271f}, {33.3680223f, 12.2602949f}, {1.3079268f, .4822211f}},
    {{-.4f, 0}, 1, {.3343603f, .3170402f}, {-.7869380f, -.3847925f, -.7784658f, .3262109f}, {-.1400568f, -.3294013f}, {-.4013568f, -.2282215f}, {28.2079754f, 5.9363155f}, {1.1040787f, .2331961f}},
    {{-.4f, 0}, -1, {.3343603f, .3170402f}, {-.7869380f, .3847925f, -.7784658f, -.3262109f}, {-.3478448f, -.1532475f}, {-.4032645f, .2282215f}, {28.2079754f, 5.9363155f}, {1.1040787f, .2331961f}},
    {{-.22f, .13f}, 1, {.1316050f, .2296337f}, {-.8910029f, -.4108678f, -.7494202f, .4418775f}, {-.1652766f, -.3516272f}, {-.4153049f, -.2170330f}, {31.6413982f, 8.3206801f}, {1.2431907f, .3250170f}},
    {{-.22f, .13f}, -1, {.2517191f, .1320644f}, {-.7751603f, .5067493f, -.8293900f, -.3065569f}, {-.3771220f, -.1743405f}, {-.3837137f, .3007839f}, {29.4674816f, 8.3933917f}, {1.1511838f, .3319766f}},
    {{.17f, -.14f}, 1, {-.0587332f, -.2091827f}, {-.8371165f, -.6763818f, -.8973621f, .4496153f}, {-.0768830f, -.3995784f}, {-.3533909f, -.3858021f}, {34.4295332f, 15.6825425f}, {1.3449710f, .6192155f}},
    {{.17f, -.14f}, -1, {-.2375371f, -.0645791f}, {-.9599841f, .5882480f, -.7880008f, -.5731537f}, {-.4564220f, -.0895287f}, {-.3973716f, .2484524f}, {36.0790893f, 15.5495014f}, {1.4183258f, .6088398f}},
  };
  const Vector2f vel(.31f, -.27f);
  for(const Sample& s : samples)
  {
    SCOPED_TRACE(::testing::Message() << "pitch,roll=" << s.pose.transpose() << " side=" << s.side);
    const auto state = K1ParallelAnkle::serialToParallel(s.pose, vel, s.side);
    ASSERT_TRUE(state.has_value());
    const auto cmd = K1ParallelAnkle::parallelToSerialCommand(s.pose, vel, {.41f, .23f}, {25.f, 21.f}, {1.f, .8f}, s.side);
    ASSERT_TRUE(cmd.has_value());
    for(int i = 0; i < 2; ++i)
    {
      EXPECT_NEAR(state->linkage.q[i], s.q[i], 2e-6f);
      for(int j = 0; j < 2; ++j)
        EXPECT_NEAR(state->linkage.jacobian(i, j), s.J[i * 2 + j], 2e-6f);
      EXPECT_NEAR(state->velocity[i], s.dq[i], 2e-6f);
      EXPECT_NEAR(cmd->target[i], s.target[i], 3e-6f);
      EXPECT_NEAR(cmd->kp[i], s.kp[i], 5e-5f);
      EXPECT_NEAR(cmd->kd[i], s.kd[i], 3e-6f);
    }
  }
}

GTEST_TEST(K1ParallelAnkle, UnreachablePoseHasNoCommand)
{
  for(const int side : {1, -1})
  {
    const Vector2f pos(-3.1f, -2.8f * static_cast<float>(side));
    EXPECT_FALSE(K1ParallelAnkle::linkage(pos.x(), pos.y(), side));
    EXPECT_FALSE(K1ParallelAnkle::parallelToSerialCommand(pos, Vector2f::Zero(), Vector2f::Zero(), {25, 25}, {1, 1}, side));
  }
}
