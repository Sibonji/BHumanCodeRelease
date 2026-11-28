/**
 * @file BallSearch.h
 *
 * This file declares a ball search behavior.
 *
 * @author Arne Hasselbring
 */

#pragma once

#include "Debugging/Annotation.h"
#include "Tools/BehaviorControl/Strategy/Agent.h"
#include "Tools/BehaviorControl/Strategy/BehaviorBase.h"
#include "Representations/BehaviorControl/SkillRequest.h"
#include <regex> // not needed in header, but would otherwise be broken by CABSL

class BallSearch;

#ifdef __INTELLISENSE__
#define INTELLISENSE_PREFIX BallSearch::
#endif
#include "Tools/BehaviorControl/Cabsl.h"

class BallSearch : public cabsl::Cabsl<BallSearch>, public BehaviorBase
{
public:
  BallSearch();

  void preProcess() override;

  void postProcess() override;

  SkillRequest execute(const Agent& agent);

private:
  ActivationGraph activationGraph;
  SkillRequest skillRequest; /**< Skill request for ballSearch behavior */
  static constexpr float goalLineXOffset = 250.f;
  const Agent* agent;

  option(Root)
  {
    const Pose2f goalCenterOnFieldWithOffset(0.f, std::max(theFieldDimensions.xPosOwnGoalLine + goalLineXOffset, agent->baseTranslation.x()), 0.f);

    //the initial ballSearch
    initial_state(initial)
    {
      transition
      {
        ANNOTATION("BallSearch", "is active");
        if(agent->isGoalkeeper)
          goto goalkeeper;
        else
          goto fieldPlayer;
      }
    }

    // if the ball is lost in a non-standard situation, the robot will use the ball search particles to search the ball.
    state(fieldPlayer)
    {
      transition
      {
        if(agent->isGoalkeeper)
          goto goalkeeper;
      }
      action
      {
        skillRequest = SkillRequest::Builder::observe(theBallSearchParticles.positionToSearch(*agent));
      }
    }

    //BallSearch Behavior for the Goalkeeper
    state(goalkeeper)
    {
      transition
      {
        if((theGameState.isCornerKick() || (theGameState.isGoalKick() && theGameState.isForOpponentTeam())) &&
           theFrameInfo.getTimeSince(theGameState.timeWhenStateStarted) < 10000)
          goto goalkeeperStandardSituation;
      }
      action
      {
        if(theGameState.isGoalKick() && theGameState.isForOwnTeam())
          skillRequest = SkillRequest::Builder::observe(theBallSearchParticles.positionToSearch(*agent));
        else
          skillRequest = SkillRequest::Builder::walkTo(goalCenterOnFieldWithOffset);
      }
    }

    // during a standard situation the goalkeeper will remain at the current position
    state(goalkeeperStandardSituation)
    {
      transition
      {
        if((!theGameState.isCornerKick() && !(theGameState.isGoalKick() && theGameState.isForOpponentTeam())) ||
           theFrameInfo.getTimeSince(theGameState.timeWhenStateStarted) > 10000)
        {
          goto goalkeeper;
        }
      }
      action
      {
        skillRequest = SkillRequest::Builder::stand();
      }
    }
  }
};
#undef action
#undef transition
