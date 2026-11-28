#include "Framework/ThreadFrame.h"
#include "Modules/Infrastructure/GameStateProvider/GameStateProvider.h"
#include <gtest/gtest.h>
#include <optional>
#include <string_view>

namespace
{
  class GameStateProviderTest : public ::testing::Test
  {
    class TestThread : public ThreadFrame
    {
    public:
      TestThread() :
        ThreadFrame(Settings("SimulatedK1", 0.002f, Settings::k1, 5, Settings::blue, Settings::red, 1, "Default", "Default", 0), "test")
      {}

    private:
      int getPriority() const override { return 0; }
      void init() override {}
      bool main() override { return false; }
      void terminate() override {}
    };

    TestThread thread;
    std::optional<GameStateProvider> provider;
    void (*updateGameState)(Streamable&) = nullptr;

  protected:
    void SetUp() override
    {
      thread.setGlobals();
      provider.emplace();
      for(const auto& info : GameStateProviderBase::getModuleInfo())
        if(std::string_view(info.representation) == "GameState")
          updateGameState = info.update;
      ASSERT_NE(updateGameState, nullptr);
      Blackboard::getInstance().alloc<GameState>("GameState").playerState = GameState::active;
      packet().gamePhase = GAME_PHASE_NORMAL;
      packet().teams[0].teamNumber = 5;
      packet().teams[1].teamNumber = 70;
      packet().playersPerTeam = 3;
    }

    void TearDown() override
    {
      if(Blackboard::getInstance().exists("GameState"))
        Blackboard::getInstance().free("GameState");
    }

    GameControllerData& packet()
    {
      return static_cast<GameControllerData&>(Blackboard::getInstance()["GameControllerData"]);
    }

    const GameState& update(unsigned frameTime)
    {
      static_cast<FrameInfo&>(Blackboard::getInstance()["FrameInfo"]).time = frameTime;
      updateGameState(*provider);
      return static_cast<const GameState&>(Blackboard::getInstance()["GameState"]);
    }

    void startKickOffByWhistle()
    {
      packet().state = STATE_SET;
      packet().setPlay = SET_PLAY_NONE;
      packet().kickingTeam = 5;
      packet().timeLastPacketReceived = 10000;
      ASSERT_EQ(update(10000).state, GameState::waitForOwnKickOff);
      auto& whistle = static_cast<Whistle&>(Blackboard::getInstance()["Whistle"]);
      whistle.channelsUsedForWhistleDetection = 1;
      whistle.confidenceOfLastWhistleDetection = 2.f;
      whistle.lastTimeWhistleDetected = 10010;
      ASSERT_EQ(update(10010).state, GameState::ownKickOff);
    }
  };
}

TEST_F(GameStateProviderTest, FreshBallFreeEndsKickOffBeforeLocalTimer)
{
  ASSERT_NO_FATAL_FAILURE(startKickOffByWhistle());
  const unsigned deadline = update(10020).timeWhenStateEnds;
  packet().state = STATE_PLAYING;
  packet().setPlay = SET_PLAY_NONE;
  packet().secondaryTime = 0;
  packet().timeLastPacketReceived = 10030;
  EXPECT_EQ(update(10030).state, GameState::ownKickOff);

  packet().kickingTeam = KICKING_TEAM_NONE;
  packet().timeLastPacketReceived = 11000;
  EXPECT_EQ(update(17000).state, GameState::ownKickOff); // Too old, even though it has not been integrated yet.
  EXPECT_EQ(update(17001).state, GameState::ownKickOff); // Same packet on the next frame.

  packet().timeLastPacketReceived = 17002;
  ASSERT_LT(17002u, deadline);
  const auto& state = update(17002);
  EXPECT_EQ(state.state, GameState::playing);
  EXPECT_EQ(state.timeWhenStateStarted, 17002u);
  EXPECT_EQ(state.timeWhenStateEnds, 0u);
}

TEST_F(GameStateProviderTest, LocalTimerEndsKickOffWithoutBallFree)
{
  packet().state = STATE_PLAYING;
  packet().setPlay = SET_PLAY_NONE;
  packet().kickingTeam = 5;
  packet().secondaryTime = 10;
  packet().timeLastPacketReceived = 10000;
  const auto& kickOff = update(10000);
  ASSERT_EQ(kickOff.state, GameState::ownKickOff);
  const unsigned deadline = kickOff.timeWhenStateEnds;
  packet().secondaryTime = 0;
  packet().timeLastPacketReceived = 10010;
  EXPECT_EQ(update(10010).state, GameState::ownKickOff);
  EXPECT_EQ(update(deadline - 1).state, GameState::ownKickOff);
  EXPECT_EQ(update(deadline).state, GameState::playing);
}

TEST_F(GameStateProviderTest, FreshBallFreeEndsFreeKick)
{
  packet().state = STATE_PLAYING;
  packet().setPlay = SET_PLAY_DIRECT_FREE_KICK;
  packet().kickingTeam = 70;
  packet().secondaryTime = 45;
  packet().timeLastPacketReceived = 10000;
  ASSERT_EQ(update(10000).state, GameState::opponentDirectFreeKick);

  packet().secondaryTime = 0;
  packet().timeLastPacketReceived = 10010;
  EXPECT_EQ(update(10010).state, GameState::opponentDirectFreeKick);

  packet().setPlay = SET_PLAY_NONE;
  packet().kickingTeam = KICKING_TEAM_NONE;
  packet().timeLastPacketReceived = 10020;
  EXPECT_EQ(update(10020).state, GameState::playing);
}
