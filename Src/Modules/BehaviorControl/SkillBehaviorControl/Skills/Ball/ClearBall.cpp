/**
 * @file ClearBall.cpp
 *
 * This file defines an implementation of the ClearBall skill.
 *
 * @author Nico Holsten
 */

#include "SkillBehaviorControl.h"
#include "Representations/Configuration/KickInfo.h"

option((SkillBehaviorControl) ClearBall,
       vars((Angle)(0_deg) kickAngleInField,
            (KickInfo::KickType)(KickInfo::rlKickDynamic) kickType,
            (float)(std::numeric_limits<float>::max()) kickLength))
{
  // ClearTarget is computed lazily and there may be no legal clearance this frame.
  theClearTarget.update();

  common_transition
  {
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
      if(!theClearTarget.isValid)
      {
        Stand();
        LookActive({.withBall = true, .onlyOwnBall = true});
        return;
      }
      GoToBallAndKick({.targetDirection = theClearTarget.kickAngle,
                       .kickType = theClearTarget.kickType,
                       .length = theClearTarget.kickLength});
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
