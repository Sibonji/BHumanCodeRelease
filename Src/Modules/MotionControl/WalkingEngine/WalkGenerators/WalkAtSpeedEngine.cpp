/**
 * @file WalkAtSpeedEngine.cpp
 *
 * This file implements a module that provides walk generators.
 *
 * @author Arne Hasselbring
 */

#include "WalkAtSpeedEngine.h"
#include "Representations/MotionControl/MotionRequest.h"
#include "Framework/Settings.h"

MAKE_MODULE(WalkAtSpeedEngine);

void WalkAtSpeedEngine::update(WalkAtAbsoluteSpeedGenerator& walkAtAbsoluteSpeedGenerator)
{
  const auto absolute = [this](const Pose2f& requestSpeed, const MotionPhase& lastPhase)
  {
    if(theWalkGenerator.createPhaseAtVelocity)
      return theWalkGenerator.createPhaseAtVelocity(requestSpeed, lastPhase, false);
    const Vector2f useMaxSpeed(requestSpeed.translation.x() >= 0.f ? theWalkingEngineOutput.maxSpeed.translation.x() : std::abs(theWalkingEngineOutput.maxSpeedBackwards),
                               theWalkingEngineOutput.maxSpeed.translation.y());
    const Pose2f speedScaling(std::abs(requestSpeed.rotation) / theWalkingEngineOutput.maxSpeed.rotation, requestSpeed.translation.array() / useMaxSpeed.array());
    return createPhase(requestSpeed, speedScaling, lastPhase);
  };
  walkAtAbsoluteSpeedGenerator.createPhaseToTarget = absolute;
  walkAtAbsoluteSpeedGenerator.createPhase = [absolute](const MotionRequest& request, const MotionPhase& lastPhase)
  {
    return absolute(request.walkSpeed, lastPhase);
  };
}

void WalkAtSpeedEngine::update(WalkAtRelativeSpeedGenerator& walkAtRelativeSpeedGenerator)
{
  walkAtRelativeSpeedGenerator.createPhase = [this](const MotionRequest& motionRequest, const MotionPhase& lastPhase)
  {
    if(theWalkGenerator.createPhaseAtVelocity)
    {
      const auto& ratio = motionRequest.walkSpeed;
      const auto& maxSpeed = theWalkingEngineOutput.maxSpeed;
      return theWalkGenerator.createPhaseAtVelocity(Pose2f(ratio.rotation * maxSpeed.rotation,
                                                    ratio.translation.x() * (ratio.translation.x() >= 0.f ? maxSpeed.translation.x() : theWalkingEngineOutput.maxSpeedBackwards),
                                                    ratio.translation.y() * maxSpeed.translation.y()), lastPhase, false);
    }
    return createPhase(Pose2f(theWalkingEngineOutput.maxSpeed.rotation,
                              motionRequest.walkSpeed.translation.x() > 0.f ? theWalkingEngineOutput.maxSpeed.translation.x() : std::abs(theWalkingEngineOutput.maxSpeedBackwards), theWalkingEngineOutput.maxSpeed.translation.y()),
                       motionRequest.walkSpeed, lastPhase);
  };
}

std::unique_ptr<MotionPhase> WalkAtSpeedEngine::createPhase(const Pose2f& walkTarget, const Pose2f& walkSpeed, const MotionPhase& lastPhase) const
{
  Pose2f walkSpeedScaled = walkSpeed;
  const float factor = std::abs(walkSpeedScaled.translation.x()) > 1.f || std::abs(walkSpeedScaled.translation.y()) > 1.f || std::abs(walkSpeedScaled.rotation) > 1.f ?
                       std::max(std::abs(walkSpeedScaled.rotation), std::max(std::abs(walkSpeedScaled.translation.x()), std::abs(walkSpeedScaled.translation.y()))) :
                       1.f;
  walkSpeedScaled.rotation /= factor;
  walkSpeedScaled.translation /= factor;

  Pose2f stepTarget = walkTarget;
  if(walkSpeedScaled.translation.x() < 0.f)
    stepTarget.translation.x() *= -1.f;
  if(walkSpeedScaled.translation.y() < 0.f)
    stepTarget.translation.y() *= -1.f;

  const bool isLeftPhase = theWalkGenerator.isNextLeftPhase(lastPhase, stepTarget);
  stepTarget.rotation = theWalkGenerator.getRotationRange(isLeftPhase, walkSpeedScaled, stepTarget).clamped(walkTarget.rotation * walkSpeedScaled.rotation);

  std::vector<Vector2f> translationPolygon;
  std::vector<Vector2f> translationPolygonNoCenter;
  theWalkGenerator.getTranslationPolygon(isLeftPhase, stepTarget.rotation, lastPhase, walkSpeedScaled, stepTarget, translationPolygon, translationPolygonNoCenter, false, false, false, false);

  Vector2f backRight(0.f, 0.f);
  Vector2f frontLeft(0.f, 0.f);
  for(const Vector2f& edge : translationPolygon)
  {
    backRight.x() = std::min(backRight.x(), edge.x());
    backRight.y() = std::min(backRight.y(), edge.y());
    frontLeft.x() = std::max(frontLeft.x(), edge.x());
    frontLeft.y() = std::max(frontLeft.y(), edge.y());
  }

  stepTarget.translation.x() = walkSpeedScaled.translation.x() >= 0.f ? frontLeft.x() : backRight.x();
  stepTarget.translation.y() = walkSpeedScaled.translation.y() >= 0.f ? frontLeft.y() : backRight.y();
  return theWalkGenerator.createPhase(stepTarget, lastPhase, 0.f);
}
