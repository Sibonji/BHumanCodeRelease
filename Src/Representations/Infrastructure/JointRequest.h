#pragma once

#include "JointAngles.h"
#include "StiffnessData.h"
#include "Representations/MotionControl/JointStiffnessMap.h"
#include "Streaming/AutoStreamable.h"
#include "Debugging/Debugging.h"
#include <cmath>

STREAMABLE_WITH_BASE(JointRequest, JointAngles,
{
  JointRequest();

  void draw();

  /** Initializes this instance with the mirrored data of other. */
  void mirror(const JointRequest& other);

  /** Returns the mirrored angle of joint. */
  Angle mirror(Joints::Joint joint) const;

  bool hasGainOverride(size_t joint) const { return !isTorqueControl && kp[joint] >= 0.f && kd[joint] >= 0.f; }

  /** Checks if the JointRequest is valid. */
  bool isValid(bool allowUseDefault = true) const,

  (StiffnessData) stiffnessData, /**< the stiffness for all joints */
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) kp, /**< Position gains at 100% stiffness; -1 uses the motor parameters. */
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) kd, /**< Velocity gains, paired with kp. */

  (bool)(false) isTorqueControl, /**< Is torque control? */

  (JointStiffnessMapping::Type)(JointStiffnessMapping::Type::regular) jointStiffnessMapping, /**< Which stiffness/damping mapping shall be used? */
});
