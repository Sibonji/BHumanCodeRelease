#include "K1ParallelAnkle.h"
#include <cmath>

std::optional<K1ParallelAnkle::Linkage> K1ParallelAnkle::linkage(float pitch, float roll, int side)
{
  // K1_parallel.urdf dimensions in metres, in the left leg frame (studio_ankle.py).
  constexpr float mx[] = {-.0014708f, -.0096782f}, my[] = {.0242f, -.0238f}, mz[] = {-.08164f, -.14007f};
  constexpr float a[] = {.040849f, .033003f}, b[] = {-.0035192f, -.024327f};
  constexpr float rodX[] = {-.068181f, -.052128f}, rodZ[] = {-.14253f, -.063298f};
  constexpr float ox = .00019706f, oy = .0002f, oz = -.24519f;
  const float reflection = static_cast<float>(side);
  const float cp = std::cos(pitch), sp = std::sin(pitch), cr = std::cos(reflection * roll), sr = std::sin(reflection * roll);
  Linkage result;
  for(int i = 0; i < 2; ++i)
  {
    const float hx = mx[i] - ox + a[i] + rodX[i], hy = my[i] - oy, hz = mz[i] - oz + b[i] + rodZ[i];
    const float y = cr * hy - sr * hz, z = sr * hy + cr * hz;
    const float footX = cp * hx + sp * z, footZ = -sp * hx + cp * z;
    const float x = footX + ox - mx[i], dy = y + oy - my[i], dz = footZ + oz - mz[i];
    const float A = x * a[i] + dz * b[i], B = x * b[i] - dz * a[i];
    const float C = (x * x + dy * dy + dz * dz + a[i] * a[i] + b[i] * b[i] - rodX[i] * rodX[i] - rodZ[i] * rodZ[i]) * .5f;
    const float radius = std::hypot(A, B);
    if(!(std::abs(C) < radius))
      return std::nullopt;

    const float q = std::atan2(B, A) - std::acos(C / radius); // root continuous at URDF zero
    const float cq = std::cos(q), sq = std::sin(q);
    const float cx = a[i] * cq + b[i] * sq, cz = -a[i] * sq + b[i] * cq;
    const float rx = x - cx, rz = dz - cz, den = rx * cz - rz * cx;
    if(std::abs(den) < 1e-5f)
      return std::nullopt;
    result.q[i] = q;
    result.jacobian(i, 0) = (rx * footZ - rz * footX) / den;
    result.jacobian(i, 1) = reflection * (rx * sp * y - dy * z + rz * cp * y) / den;
  }
  return result;
}

std::optional<K1ParallelAnkle::ParallelState> K1ParallelAnkle::serialToParallel(const Vector2f& pos, const Vector2f& vel, int side)
{
  if(const auto l = linkage(pos.x(), pos.y(), side))
    return ParallelState{*l, l->jacobian * vel};
  return std::nullopt;
}

std::optional<K1ParallelAnkle::SerialCommand> K1ParallelAnkle::parallelToSerialCommand(const Vector2f& pos, const Vector2f& vel,
                                                                                       const Vector2f& target, const Vector2f& kp, const Vector2f& kd, int side)
{
  const auto state = serialToParallel(pos, vel, side);
  if(!state)
    return std::nullopt;
  const Matrix2f& J = state->linkage.jacobian;
  const Matrix2f weights = J.cwiseAbs2().transpose();
  SerialCommand command{pos, weights * kp, weights * kd};
  // Virtual work: match J^T * motorTorque using a diagonal serial PD controller.
  const Vector2f torque = J.transpose() * (kp.cwiseProduct(target - state->linkage.q) - kd.cwiseProduct(state->velocity));
  for(int i = 0; i < 2; ++i)
    if(command.kp[i] > 0.f)
      command.target[i] += (torque[i] + command.kd[i] * vel[i]) / command.kp[i];
  return command;
}
