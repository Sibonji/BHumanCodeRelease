/**
 * @file GoToBallWaitAndKick.cpp
 *
 * This file implements an implementation for the GoToBallWaitAndKick skill.
 *
 * @author Lasse Keller
 */

#include "SkillBehaviorControl.h"

option((SkillBehaviorControl) GoToBallWaitAndKick,
       load((int) waitingTime,
            (Vector2f) defaultOffset,
            (float) distanceForNormalWalk,
            (float) ignoreObstaclesThreshold,
            (float) ignoreDynamicObstaclesThreshold,
            (float) kickDistanceThreshold,
            (Angle) kickAngleThreshold))
{
  const auto calculateWaitingPose = [&]() -> Pose2f
  {
    Vector2f kickTarget(theFieldDimensions.xPosOpponentGoalLine, 0.f);
    if(theSkillRequest.passTarget > 0)
    {
      for(const auto& teammate : theGlobalTeammatesModel.teammates)
      {
        if(teammate.playerNumber == theSkillRequest.passTarget)
        {
          kickTarget = teammate.pose.translation;
          break;
        }
      }
    }
    const Angle angleBallToTarget = (kickTarget - theFieldBall.recentBallPositionOnField()).angle();
    // Use parameters from the kick info to find the preferred waiting position behind the ball.
    const Vector2f kickBallOffset = defaultOffset.rotated(angleBallToTarget);
    return Pose2f(angleBallToTarget - theRobotPose.rotation, theRobotPose.inverse() * (theFieldBall.recentBallPositionOnField() - kickBallOffset));
  };

  common_transition
  {
    if(theGameState.state == GameState::ownCornerKick || theGameState.state == GameState::ownKickIn)
      goto playFromTouchline;
  }

  state(playFromTouchline)
  {
    transition
    {
      if(theGameState.state != GameState::ownCornerKick && theGameState.state != GameState::ownKickIn)
        goto notAtBall;
    }
    action
    {
      // Aiming at the goal centre from a corner points along the goal line;
      // the generic 500 mm waiting pose then lies beyond the touchline. Let
      // the ball/kick controller do the approach and alignment for a cross.
      const Vector2f ball = theFieldBall.recentBallPositionOnField();
      Vector2f target(theGameState.isCornerKick() ? theFieldDimensions.xPosOpponentPenaltyArea :
                      std::min(ball.x() + 2500.f, theFieldDimensions.xPosOpponentPenaltyArea), 0.f);
      for(const auto& teammate : theGlobalTeammatesModel.teammates)
        if(teammate.playerNumber == theSkillRequest.passTarget)
        {
          target = teammate.pose.translation;
          theFieldDimensions.clipToField(target, 1000.f);
          break;
        }
      GoToBallAndKick({.targetDirection = Angle::normalize((target - ball).angle() - theRobotPose.rotation),
                       .kickType = KickInfo::rlKickDynamic,
                       .length = (target - ball).norm()});
    }
  }

  initial_state(notAtBall)
  {
    transition
    {
      const Pose2f targetPose = calculateWaitingPose();
      if(targetPose.translation.squaredNorm() < sqr(kickDistanceThreshold) &&
         std::abs(targetPose.rotation) < kickAngleThreshold)
      {
        if(theSkillRequest.passTarget == -1)
          goto kick;
        else
          goto wait;
      }
      if(action_done)
        goto wait;
    }
    action
    {
      LookAtBall();
      const Pose2f targetPose = calculateWaitingPose();
      WalkToPoint({.target = targetPose,
                   .reduceWalkSpeedType = targetPose.translation.squaredNorm() > sqr(distanceForNormalWalk) ? ReduceWalkSpeedType::noChange : ReduceWalkSpeedType::normal,
                   .rough = targetPose.translation.squaredNorm() <= sqr(ignoreObstaclesThreshold),
                   .disableObstacleAvoidance = targetPose.translation.squaredNorm() <= sqr(ignoreDynamicObstaclesThreshold),
                   .disableAvoidFieldBorder = true,
                   .targetOfInterest = theFieldBall.recentBallPositionRelative() });
    }
  }

  state(wait)
  {
    transition
    {
      if(state_time > waitingTime && theSkillRequest.passTarget != -1)
        goto pass;
      if(state_time > waitingTime && theSkillRequest.passTarget == -1)
        goto kick;
    }
    action
    {
      Stand();
      LookLeftAndRight();
    }
  }

  state(pass)
  {
    action
    {
      PassToTeammate({.playerNumber = theSkillRequest.passTarget,
                      .passedWaitingTime = waitingTime});
    }
  }

  state(kick)
  {
    action
    {
      KickAtGoal();
    }
  }
}
