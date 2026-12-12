/*
Copyright 2022 NVIDIA CORPORATION (the Lidar tests, on which this file is based)
Modifications copyright 2026 the authors of this fork

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/
#include <gtest/gtest.h>

#include <random>

#include "nvblox/core/types.h"
#include "nvblox/sensors/sonar_3d.h"
#include "nvblox/tests/utils.h"

using namespace nvblox;

namespace {

constexpr float kDegToRad = M_PI / 180.0f;

/// Water Linked Sonar 3D-15 in its 90 x 40 degree mode, and in its 40 x 40 mode
const Sonar3D kWide(256, 64, 90.0f * kDegToRad, 40.0f * kDegToRad, 0.2f);
const Sonar3D kNarrow(256, 64, 40.0f * kDegToRad, 40.0f * kDegToRad, 0.2f);

/// Beam direction from azimuth and elevation (x forward, y right, z down)
Vector3f beam(float azimuth_rad, float elevation_rad) {
  return Vector3f(cos(elevation_rad) * cos(azimuth_rad),
                  cos(elevation_rad) * sin(azimuth_rad), sin(elevation_rad));
}

class Sonar3DTest : public ::testing::TestWithParam<Sonar3D> {};

}  // namespace

TEST_P(Sonar3DTest, BeamsHitPixelCentres) {
  const Sonar3D& sonar = GetParam();
  const float step_az = sonar.horizontal_fov_rad() / (sonar.width() - 1);
  const float step_el = sonar.vertical_fov_rad() / (sonar.height() - 1);
  for (int u = 0; u < sonar.width(); u += 5) {
    for (int v = 0; v < sonar.height(); v += 3) {
      const Vector3f b = beam(-sonar.horizontal_fov_rad() / 2 + u * step_az,
                              -sonar.vertical_fov_rad() / 2 + v * step_el);
      // Pixel to beam
      EXPECT_TRUE(sonar.vectorFromPixelIndices(Index2D(u, v)).isApprox(b, 1e-5))
          << u << " " << v;
      // Beam to pixel
      Vector2f u_C;
      ASSERT_TRUE(sonar.project(7.0f * b, &u_C)) << u << " " << v;
      EXPECT_NEAR(u_C.x(), u + 0.5f, 1e-3);
      EXPECT_NEAR(u_C.y(), v + 0.5f, 1e-3);
      Index2D index;
      ASSERT_TRUE(sonar.project(7.0f * b, &index));
      EXPECT_EQ(index, Index2D(u, v));
      // Range
      EXPECT_NEAR(sonar.getDepth(7.0f * b), 7.0f, 1e-5);
      EXPECT_TRUE(
          sonar.unprojectFromPixelIndices(Index2D(u, v), 7.0f).isApprox(7 * b));
    }
  }
}

TEST_P(Sonar3DTest, Axes) {
  // +y is to the right (larger columns), +z down (larger rows).
  const Sonar3D& sonar = GetParam();
  Vector2f centre, right, down;
  ASSERT_TRUE(sonar.project(Vector3f(5, 0, 0), &centre));
  ASSERT_TRUE(sonar.project(Vector3f(5, 0.5, 0), &right));
  ASSERT_TRUE(sonar.project(Vector3f(5, 0, 0.5), &down));
  EXPECT_NEAR(centre.x(), sonar.width() / 2.0f, 1e-3);
  EXPECT_NEAR(centre.y(), sonar.height() / 2.0f, 1e-3);
  EXPECT_GT(right.x(), centre.x());
  EXPECT_NEAR(right.y(), centre.y(), 1e-3);
  EXPECT_GT(down.y(), centre.y());
  EXPECT_NEAR(down.x(), centre.x(), 1e-3);
}

TEST_P(Sonar3DTest, FieldOfView) {
  // The outer pixels reach half a pixel beyond the outer beams.
  const Sonar3D& sonar = GetParam();
  const float half_px_az =
      0.5f * sonar.horizontal_fov_rad() / (sonar.width() - 1);
  const float half_px_el =
      0.5f * sonar.vertical_fov_rad() / (sonar.height() - 1);
  const float edge_az = sonar.horizontal_fov_rad() / 2 + half_px_az;
  const float edge_el = sonar.vertical_fov_rad() / 2 + half_px_el;
  Vector2f u_C;
  for (const float sign : {-1.0f, 1.0f}) {
    EXPECT_TRUE(sonar.project(5 * beam(sign * 0.99f * edge_az, 0), &u_C));
    EXPECT_FALSE(sonar.project(5 * beam(sign * 1.01f * edge_az, 0), &u_C));
    EXPECT_TRUE(sonar.project(5 * beam(0, sign * 0.99f * edge_el), &u_C));
    EXPECT_FALSE(sonar.project(5 * beam(0, sign * 1.01f * edge_el), &u_C));
  }
  EXPECT_FALSE(sonar.project(Vector3f(-5, 0, 0), &u_C));   // behind
  EXPECT_FALSE(sonar.project(Vector3f(0.1, 0, 0), &u_C));  // too close
  EXPECT_FALSE(sonar.project(Vector3f(NAN, 0, 0), &u_C));
  // Without the viewport check, points outside still project.
  EXPECT_TRUE(sonar.project(5 * beam(1.2f * edge_az, 0), &u_C, -1.F, false));
}

TEST_P(Sonar3DTest, ViewAABBFollowsOrientation) {
  const Sonar3D& sonar = GetParam();
  constexpr float kMaxDepth = 15.0f;
  std::mt19937 rng(0);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  for (int i = 0; i < 20; i++) {
    Transform T_L_C = Transform::Identity();
    T_L_C.linear() = Eigen::Quaternionf::UnitRandom().toRotationMatrix();
    T_L_C.translation() = Vector3f(unit(rng), unit(rng), unit(rng)) * 10.0f;
    const AxisAlignedBoundingBox aabb =
        sonar.getViewAABB(T_L_C, 0.0f, kMaxDepth);
    // Contains everything in view
    for (int j = 0; j < 1000; j++) {
      const Vector2f u_C(unit(rng) * sonar.width(), unit(rng) * sonar.height());
      const Vector3f p_C =
          sonar.unprojectFromImagePlaneCoordinates(u_C, unit(rng) * kMaxDepth);
      EXPECT_TRUE(aabb.contains(T_L_C * p_C));
    }
    // But not what is behind the sonar
    EXPECT_FALSE(aabb.contains(T_L_C * Vector3f(-0.8f * kMaxDepth, 0, 0)));
  }
}

TEST_P(Sonar3DTest, Equality) {
  const Sonar3D& sonar = GetParam();
  EXPECT_TRUE(sonar == Sonar3D(sonar));
  EXPECT_FALSE(sonar == Sonar3D(sonar.width(), sonar.height(),
                                sonar.horizontal_fov_rad() * 0.5f,
                                sonar.vertical_fov_rad(), 0.2f));
}

INSTANTIATE_TEST_CASE_P(WaterLinked3D15, Sonar3DTest,
                        ::testing::Values(kWide, kNarrow));

int main(int argc, char** argv) {
  FLAGS_alsologtostderr = true;
  google::InitGoogleLogging(argv[0]);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
