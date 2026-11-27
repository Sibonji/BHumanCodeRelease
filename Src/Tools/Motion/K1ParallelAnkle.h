#pragma once

#include "MathBase/Eigen.h"
#include <optional>

/** Map K1's serial pitch/roll coordinates to its two parallel ankle cranks. */
namespace K1ParallelAnkle
{
  struct Linkage
  {
    Vector2f q;
    Matrix2f jacobian; /**< Rows: motors A/B. Columns: serial pitch/roll. */
  };

  struct ParallelState
  {
    Linkage linkage;
    Vector2f velocity;
  };

  struct SerialCommand
  {
    Vector2f target;
    Vector2f kp;
    Vector2f kd;
  };

  /** side = +1 on the left, -1 on the right. An unreachable/singular pose has no inverse. */
  std::optional<Linkage> linkage(float pitch, float roll, int side);
  std::optional<ParallelState> serialToParallel(const Vector2f& pos, const Vector2f& vel, int side);
  std::optional<SerialCommand> parallelToSerialCommand(const Vector2f& pos, const Vector2f& vel,
                                                       const Vector2f& target, const Vector2f& kp, const Vector2f& kd, int side);
}
