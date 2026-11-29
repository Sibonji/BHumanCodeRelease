/**
 * @file ClearBall.cpp
 *
 * This file defines an implementation of the ClearBall skill.
 *
 * @author Nico Holsten
 */

#include "SkillBehaviorControl.h"
#include "Platform/BHAssert.h"
#include "Representations/Configuration/KickInfo.h"

option((SkillBehaviorControl) ClearBall,
       vars((Angle)(0_deg) kickAngleInField,
            (KickInfo::KickType)(KickInfo::rlKickDynamic) kickType,
            (float)(std::numeric_limits<float>::max()) kickLength))
{
  const bool ownGoalKick = theGameState.state == GameState::ownGoalKick;
  // Normal clearances use a rated target. The goal kick has its own upfield outlet.
  if(!ownGoalKick && !theSkillRequest.keepInOwnGoalArea && !theClearTarget.isValid)
  {
    ANNOTATION("ClearBall", "ClearTarget was invalid!");
    OUTPUT_ERROR("ClearTarget was invalid!");
    theClearTarget.update();
  }

  common_transition
  {
    if(ownGoalKick)
      goto takeGoalKick;
    if(theSkillRequest.keepInOwnGoalArea)
      goto goalkeeperClearance;
  }

  initial_state(initial)
  {
    transition
    {
      if(theClearTarget.isValid && theGameState.isFreeKick())
        goto kick;
    }
    action
    {
      ASSERT(theClearTarget.isValid);
      GoToBallAndKick({.targetDirection = theClearTarget.kickAngle,
                       .kickType = theClearTarget.kickType,
                       .length = theClearTarget.kickLength});
    }
  }

  state(takeGoalKick)
  {
    transition
    {
      if(!ownGoalKick)
        goto initial;
    }
    action
    {
      if(theGameState.stopped)
      {
        Stand();
        LookActive({.withBall = true});
      }
      else
      {
        // Aim up the same flank, well inside the touchline, rather than directly at goal.
        // This works for the keeper and for a substitute taker even without a pass target.
        const Vector2f ball = theFieldBall.recentBallPositionOnField();
        const Vector2f outlet(theFieldDimensions.xPosHalfwayLine,
                              0.6f * (ball.y() >= 0.f ? theFieldDimensions.yPosLeftTouchline : theFieldDimensions.yPosRightTouchline));
        GoToBallAndKick({.targetDirection = Angle::normalize((outlet - ball).angle() - theRobotPose.rotation),
                         .kickType = KickInfo::rlKickDynamic,
                         .length = (outlet - ball).norm()});
      }
    }
  }

  state(goalkeeperClearance)
  {
    transition
    {
      if(!theSkillRequest.keepInOwnGoalArea)
        goto initial;
    }
    action
    {
      theClearTarget.update();
      if(theClearTarget.isValid)
      {
        const KickInfo::Kick& kick = theKickInfo[theClearTarget.kickType];
        const Pose2f kickPose = Pose2f(theClearTarget.kickAngle, theFieldBall.positionRelative).rotate(kick.rotationOffset).translate(kick.ballOffset);
        const Vector2f kickPosition = theRobotPose * kickPose.translation;
        if(kickPosition.x() >= theFieldDimensions.xPosOwnGoalLine &&
           theFieldDimensions.distanceToOwnGoalArea(kickPosition) <= theBehaviorParameters.goalkeeperClearMaxOutsideDistance)
        {
          GoToBallAndKick({.targetDirection = theClearTarget.kickAngle,
                           .kickType = theClearTarget.kickType,
                           .length = theClearTarget.kickLength});
          return;
        }
      }
      Stand();
      LookActive({.withBall = true, .onlyOwnBall = true});
    }
  }

  state(kick)
  {
    action
    {
      if(state_time == 0)
      {
        kickAngleInField = Angle::normalize(theClearTarget.kickAngle + theRobotPose.rotation);
        kickType = theClearTarget.kickType == KickInfo::rlKickDynamic
                   && theClearTarget.kickLength < kickLength
                   ? KickInfo::rlKickDynamicOld : theClearTarget.kickType;
        kickLength = theClearTarget.kickLength;
      }
      GoToBallAndKick({.targetDirection = kickAngleInField - theRobotPose.rotation,
                       .kickType = kickType,
                       .length = kickLength});
    }
  }
}
