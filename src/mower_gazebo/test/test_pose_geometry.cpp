// Pose-geometry tests — epic-3 M2 (plan §1 row 8 "test pose and cloud geometry";
// PLAN-v2 §1 M2 "tests (pose geometry per plan §1 row 8)").
//
// The contract under test is OpenMower-Gazebo §2 step 3:
//   "Apply T_world_model = T_world_map × T_map_base_link at spawn and every update.
//    Default to identity world alignment. For a distant map origin choose one fixed
//    offset and apply it to obstacles too."
// plus the step-2 validation ("validating frames and quaternion" — the board's
// "reject impossible" wording). No gz here by design: the test surface runs in every
// build environment.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "mower_gazebo/pose_geometry.hpp"

using mower_gazebo::Pose6;
using mower_gazebo::all_finite;
using mower_gazebo::compose;
using mower_gazebo::normalize_quaternion;
using mower_gazebo::quaternion_norm;
using mower_gazebo::wrap_pi;
using mower_gazebo::yaw_of;

namespace
{

constexpr double kEps = 1e-9;

Pose6 make_xy_yaw(double x, double y, double yaw)
{
  Pose6 p;
  p.x = x;
  p.y = y;
  p.qz = std::sin(yaw * 0.5);
  p.qw = std::cos(yaw * 0.5);
  return p;
}

}  // namespace

// Identity world alignment is the DEFAULT (step 3): composing with the identity must
// reproduce the input pose exactly (within fp eps).
TEST(PoseGeometry, IdentityWorldMapIsTheDefaultContract)
{
  const Pose6 identity{};                     // z, translation 0, quaternion (0,0,0,1)
  const Pose6 base = make_xy_yaw(0.5, -0.25, 0.7);
  const Pose6 out = compose(identity, base);
  EXPECT_NEAR(out.x, base.x, kEps);
  EXPECT_NEAR(out.y, base.y, kEps);
  EXPECT_NEAR(out.z, base.z, kEps);
  EXPECT_NEAR(yaw_of(out), yaw_of(base), kEps);
}

// A fixed offset world alignment: translation applies after the map->world rotation,
// yaw composes additively — this is the arithmetic a "distant map origin" uses, and it
// is the SAME function the obstacle baking (M6) must reproduce ("apply it to obstacles
// too").
TEST(PoseGeometry, FixedOffsetComposeMatchesHandRigidTransform)
{
  const Pose6 world_map = make_xy_yaw(100.0, 200.0, M_PI / 2.0);  // distant origin, 90°
  const Pose6 base = make_xy_yaw(1.0, 0.0, 0.0);                  // map pose: +X facing
  const Pose6 out = compose(world_map, base);
  // map +X rotated 90° -> world +Y; plus origin (100,200) => (100, 201); yaw 90°.
  EXPECT_NEAR(out.x, 100.0, 1e-6);
  EXPECT_NEAR(out.y, 201.0, 1e-6);
  EXPECT_NEAR(wrap_pi(yaw_of(out) - M_PI / 2.0), 0.0, 1e-6);
}

// The mirror feeds a rotated base pose through the SAME product at every update — check
// associativity on a concrete triple so a refactor cannot quietly change convention.
TEST(PoseGeometry, CompositionIsAssociativeOnConcreteTriple)
{
  const Pose6 a = make_xy_yaw(2.0, 3.0, 0.3);
  const Pose6 b = make_xy_yaw(1.0, -1.0, -0.9);
  const Pose6 c = make_xy_yaw(0.25, 0.75, 2.0);
  const Pose6 ab_c = compose(compose(a, b), c);
  const Pose6 a_bc = compose(a, compose(b, c));
  EXPECT_NEAR(ab_c.x, a_bc.x, 1e-9);
  EXPECT_NEAR(ab_c.y, a_bc.y, 1e-9);
  EXPECT_NEAR(wrap_pi(yaw_of(ab_c) - yaw_of(a_bc)), 0.0, 1e-9);
}

// "reject impossible": non-finite components never pass the finite gate.
TEST(PoseGeometry, RejectsNonFinite)
{
  const double bad = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  Pose6 p1{0.0, bad, 0.0, 0.0, 0.0, 0.0, 1.0};
  Pose6 p2{0.0, 0.0, 0.0, inf, 0.0, 0.0, 1.0};
  EXPECT_FALSE(all_finite(p1));
  EXPECT_FALSE(all_finite(p2));
}

// "reject impossible": a zero quaternion cannot be normalized; a valid one normalizes
// to norm 1.
TEST(PoseGeometry, QuaternionValidation)
{
  Pose6 zero{1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(normalize_quaternion(zero));
  Pose6 sloppy{0.0, 0.0, 0.0, 0.0, 0.0, 3.0, 4.0};   // norm 5, z-axis 106.26°
  EXPECT_TRUE(normalize_quaternion(sloppy));
  EXPECT_NEAR(quaternion_norm(sloppy), 1.0, kEps);
}

// yaw_of + wrap_pi behavior the verification deltas depend on (a heading crossing the
// -pi/pi seam must not read as a full-turn jump).
TEST(PoseGeometry, YawWrapsAcrossSeam)
{
  const Pose6 p = make_xy_yaw(0.0, 0.0, -M_PI + 0.01);
  EXPECT_NEAR(wrap_pi(yaw_of(p)), -M_PI + 0.01, 1e-6);
  // Convention, measured (twin insurance leg raw/12d caught the first draft of this
  // line asserting -pi): wrap_pi lands in (-pi, +pi]; +pi is a LEGAL seam reading, the
  // same heading as -pi. The verification code never compares raw wrappings across the
  // seam — it compares wrap_pi(a - b) of the DIFFERENCE, where the ±pi question cannot
  // arise for headings closer than pi.
  EXPECT_NEAR(std::fabs(wrap_pi(3.0 * M_PI)), M_PI, 1e-9);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
