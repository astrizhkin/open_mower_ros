// pose_mirror — geometry helpers (epic-3 M2, PLAN-v2 §1 M2, OpenMower-Gazebo §2 steps 1–6).
//
// Pure math, no gz / no rclcpp: this header is what the package test (plan §1 row 8
// "tests (pose geometry per plan §1 row 8)") compiles against in EVERY environment —
// including the gz-free dev-pin chain image — so the pose-composition contract has a
// chain-compiled test surface no matter how the gz-coupled executable is wired.
//
// The contract under test (plan §2 step 3, verbatim):
//   "Apply T_world_model = T_world_map × T_map_base_link at spawn and every update."
#ifndef MOWER_GAZEBO__POSE_GEOMETRY_HPP_
#define MOWER_GAZEBO__POSE_GEOMETRY_HPP_

#include <cmath>
#include <limits>

namespace mower_gazebo
{

/// A pose in the plan's 6-DOF form: translation + quaternion (x, y, z, w).
struct Pose6
{
  double x{0.0}, y{0.0}, z{0.0};
  double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
};

/// True when every component is finite — the first gate of the plan §2 step 2
/// "validating frames and quaternion" ("reject impossible" per board wording: a NaN/Inf
/// pose is the impossible pose; a large JUMP is deliberately NOT rejected here — the
/// localization-reset / Recovery rows REQUIRE the mirror to follow pose jumps).
inline bool all_finite(const Pose6 & p)
{
  const double vals[7] = {p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw};
  for (const double v : vals) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}

/// Quaternion norm; a zero (or non-finite) quaternion is the second impossible-pose form.
inline double quaternion_norm(const Pose6 & p)
{
  return std::sqrt(p.qx * p.qx + p.qy * p.qy + p.qz * p.qz + p.qw * p.qw);
}

/// Normalize in place; returns false when normalization is impossible (zero norm).
inline bool normalize_quaternion(Pose6 & p)
{
  const double n = quaternion_norm(p);
  if (!std::isfinite(n) || n < 1e-9) {
    return false;
  }
  p.qx /= n; p.qy /= n; p.qz /= n; p.qw /= n;
  return true;
}

/// Rotate a vector by a unit quaternion.
inline void rotate_vector(const Pose6 & q, double vx, double vy, double vz,
  double & ox, double & oy, double & oz)
{
  // Standard q * v * q^-1 expansion (no trig, no libraries).
  const double ix = q.qw * vx + q.qy * vz - q.qz * vy;
  const double iy = q.qw * vy + q.qz * vx - q.qx * vz;
  const double iz = q.qw * vz + q.qx * vy - q.qy * vx;
  const double iw = -q.qx * vx - q.qy * vy - q.qz * vz;
  ox = ix * q.qw + iw * -q.qx + iy * -q.qz - iz * -q.qy;
  oy = iy * q.qw + iw * -q.qy + iz * -q.qx - ix * -q.qz;
  oz = iz * q.qw + iw * -q.qz + ix * -q.qy - iy * -q.qx;
}

/// Compose two poses: `outer * inner` — the plan §2 step 3 product
/// T_world_model = T_world_map × T_map_base_link with outer = world←map (identity
/// default; "For a distant map origin choose one fixed offset and apply it to obstacles
/// too" — the SAME constant composes obstacles), inner = map←base_link.
inline Pose6 compose(const Pose6 & outer, const Pose6 & inner)
{
  Pose6 out;
  double rx, ry, rz;
  rotate_vector(outer, inner.x, inner.y, inner.z, rx, ry, rz);
  out.x = outer.x + rx;
  out.y = outer.y + ry;
  out.z = outer.z + rz;
  // Hamilton product outer ⊗ inner.
  out.qw = outer.qw * inner.qw - outer.qx * inner.qx - outer.qy * inner.qy - outer.qz * inner.qz;
  out.qx = outer.qw * inner.qx + outer.qx * inner.qw + outer.qy * inner.qz - outer.qz * inner.qy;
  out.qy = outer.qw * inner.qy - outer.qx * inner.qz + outer.qy * inner.qw + outer.qz * inner.qx;
  out.qz = outer.qw * inner.qz + outer.qx * inner.qy - outer.qy * inner.qx + outer.qz * inner.qw;
  normalize_quaternion(out);
  return out;
}

/// Yaw (heading) of a pose's quaternion, radians about +Z.
inline double yaw_of(const Pose6 & p)
{
  return std::atan2(2.0 * (p.qw * p.qz + p.qx * p.qy), 1.0 - 2.0 * (p.qy * p.qy + p.qz * p.qz));
}

/// Wrap an angle difference into [-pi, pi].
inline double wrap_pi(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

}  // namespace mower_gazebo

#endif  // MOWER_GAZEBO__POSE_GEOMETRY_HPP_
