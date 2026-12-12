/*
Copyright 2022 NVIDIA CORPORATION (the Lidar sensor, on which this file is
based) Modifications copyright 2026 the authors of this fork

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
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "nvblox/core/internal/error_check.h"
#include "nvblox/geometry/transforms.h"
#include "nvblox/interpolation/interpolation_2d.h"

namespace nvblox {

Sonar3D::Sonar3D(int width, int height, float horizontal_fov_rad,
                 float vertical_fov_rad, float min_valid_range_m)
    : width_(width),
      height_(height),
      horizontal_fov_rad_(horizontal_fov_rad),
      vertical_fov_rad_(vertical_fov_rad),
      min_valid_range_m_(min_valid_range_m),
      min_valid_range_squared_m_(min_valid_range_m * min_valid_range_m) {
  NVBLOX_CHECK(width_ >= 2 && height_ >= 2, "");
  NVBLOX_CHECK(horizontal_fov_rad_ > 0.f && horizontal_fov_rad_ < M_PI, "");
  NVBLOX_CHECK(vertical_fov_rad_ > 0.f && vertical_fov_rad_ < M_PI, "");
  NVBLOX_CHECK(min_valid_range_m_ > 0.f, "");
  // The first and last beams lie on the edges of the field of view, hence N - 1
  rads_per_pixel_azimuth_ =
      horizontal_fov_rad_ / static_cast<float>(width_ - 1);
  rads_per_pixel_elevation_ =
      vertical_fov_rad_ / static_cast<float>(height_ - 1);
  azimuth_pixels_per_rad_ = 1.0f / rads_per_pixel_azimuth_;
  elevation_pixels_per_rad_ = 1.0f / rads_per_pixel_elevation_;
}

bool Sonar3D::isInValidRange(const Vector3f& p_C) const {
  return allFinite(p_C) && p_C.squaredNorm() >= min_valid_range_squared_m_;
}

bool Sonar3D::project(const Vector3f& p_C, Vector2f* u_C, const float,
                      const bool check_viewport) const {
  if (!isInValidRange(p_C)) {
    return false;
  }
  // To spherical coordinates
  const float azimuth_rad = atan2f(p_C.y(), p_C.x());
  const float elevation_rad =
      atan2f(p_C.z(), sqrtf(p_C.x() * p_C.x() + p_C.y() * p_C.y()));

  // To image plane coordinates. The centre of pixel 0 is at 0.5, on the edge of
  // the field of view.
  const float u_float =
      (azimuth_rad + horizontal_fov_rad_ / 2.0f) * azimuth_pixels_per_rad_ +
      0.5f;
  const float v_float =
      (elevation_rad + vertical_fov_rad_ / 2.0f) * elevation_pixels_per_rad_ +
      0.5f;

  if (check_viewport && (u_float < 0.0f || u_float >= width_ ||
                         v_float < 0.0f || v_float >= height_)) {
    return false;
  }
  *u_C = Vector2f(u_float, v_float);
  return true;
}

bool Sonar3D::project(const Vector3f& p_C, Index2D* u_C, const float,
                      const bool check_viewport) const {
  Vector2f u_C_float;
  const bool res = project(p_C, &u_C_float, -1.F, check_viewport);
  *u_C = u_C_float.array().floor().matrix().cast<int>();
  return res;
}

float Sonar3D::getDepth(const Vector3f& p_C) const { return p_C.norm(); }

Vector2f Sonar3D::pixelIndexToImagePlaneCoordsOfCenter(
    const Index2D& u_C) const {
  return u_C.cast<float>() + Vector2f(0.5f, 0.5f);
}

Index2D Sonar3D::imagePlaneCoordsToPixelIndex(const Vector2f& u_C) const {
  return u_C.array().floor().cast<int>();
}

Vector3f Sonar3D::unprojectFromImagePlaneCoordinates(const Vector2f& u_C,
                                                     const float depth) const {
  return depth * vectorFromImagePlaneCoordinates(u_C);
}

Vector3f Sonar3D::unprojectFromPixelIndices(const Index2D& u_C,
                                            const float depth) const {
  return depth * vectorFromPixelIndices(u_C);
}

Vector3f Sonar3D::vectorFromImagePlaneCoordinates(const Vector2f& u_C) const {
  // No bounds checking, as for the other sensors.
  const float azimuth_rad =
      (u_C.x() - 0.5f) * rads_per_pixel_azimuth_ - horizontal_fov_rad_ / 2.0f;
  const float elevation_rad =
      (u_C.y() - 0.5f) * rads_per_pixel_elevation_ - vertical_fov_rad_ / 2.0f;
  return Vector3f(cosf(elevation_rad) * cosf(azimuth_rad),
                  cosf(elevation_rad) * sinf(azimuth_rad), sinf(elevation_rad));
}

Vector3f Sonar3D::vectorFromPixelIndices(const Index2D& u_C) const {
  return vectorFromImagePlaneCoordinates(
      pixelIndexToImagePlaneCoordsOfCenter(u_C));
}

AxisAlignedBoundingBox Sonar3D::getViewAABB(const Transform& T_L_C, const float,
                                            const float max_depth) const {
  // Box around the sector in the sensor frame. Both fields of view are below
  // pi, so the sector lies in front of the sensor (x >= 0), and its extent in y
  // and z is reached on the far sphere at the edge of the field of view.
  // Half a pixel is added on each side because the outer pixels reach that far.
  const float half_h =
      std::min(horizontal_fov_rad_ / 2.0f + rads_per_pixel_azimuth_ / 2.0f,
               static_cast<float>(M_PI) / 2.0f);
  const float half_v =
      std::min(vertical_fov_rad_ / 2.0f + rads_per_pixel_elevation_ / 2.0f,
               static_cast<float>(M_PI) / 2.0f);
  const Vector3f min_C(0.0f, -max_depth * sinf(half_h),
                       -max_depth * sinf(half_v));
  const Vector3f max_C(max_depth, max_depth * sinf(half_h),
                       max_depth * sinf(half_v));

  // Rotate its corners into the layer frame.
  Vector3f aabb_min, aabb_max;
  aabb_min.setConstant(std::numeric_limits<float>::max());
  aabb_max.setConstant(std::numeric_limits<float>::lowest());
  for (int corner_idx = 0; corner_idx < 8; corner_idx++) {
    const Vector3f corner_C((corner_idx & 1) ? max_C.x() : min_C.x(),
                            (corner_idx & 2) ? max_C.y() : min_C.y(),
                            (corner_idx & 4) ? max_C.z() : min_C.z());
    const Vector3f corner_L = T_L_C * corner_C;
    aabb_min = aabb_min.cwiseMin(corner_L);
    aabb_max = aabb_max.cwiseMax(corner_L);
  }
  return AxisAlignedBoundingBox(aabb_min, aabb_max);
}

bool Sonar3D::interpolateDepthImage(const DepthImageConstView frame,
                                    const Vector2f& u_px,
                                    const Vector3f& p_voxel_center_C,
                                    const float voxel_size, float* image_value,
                                    Index2D* u_px_closest_ptr) const {
  // Same as Lidar::interpolateDepthImage().
  const float linear_interpolation_max_allowable_difference_m =
      linear_interpolation_max_allowable_difference_vox_ * voxel_size;
  const float nearest_interpolation_max_allowable_squared_dist_to_ray_m = powf(
      nearest_interpolation_max_allowable_dist_to_ray_vox_ * voxel_size, 2);

  Index2D u_px_closest = u_px.array().floor().cast<int>();

  // Try linear interpolation first
  interpolation::Interpolation2DNeighbours<float> neighbours;
  bool linear_interpolation_success = interpolation::interpolate2DLinear<
      float, interpolation::checkers::PixelIsValidDepth>(
      frame, u_px, image_value, &neighbours);

  // Don't interpolate over a discontinuity
  if (linear_interpolation_success) {
    const float d00 = fabsf(neighbours.p00 - *image_value);
    const float d01 = fabsf(neighbours.p01 - *image_value);
    const float d10 = fabsf(neighbours.p10 - *image_value);
    const float d11 = fabsf(neighbours.p11 - *image_value);
    const float maximum_depth_difference_to_neighbours =
        fmaxf(fmaxf(d00, d01), fmaxf(d10, d11));
    if (maximum_depth_difference_to_neighbours >
        linear_interpolation_max_allowable_difference_m) {
      linear_interpolation_success = false;
    }
  }

  // Otherwise use the nearest beam, if the voxel is close to its centre line
  if (!linear_interpolation_success) {
    if (!interpolation::interpolate2DClosest<float>(frame, u_px, image_value,
                                                    &u_px_closest)) {
      return false;
    }
    const Vector3f closest_ray = vectorFromPixelIndices(u_px_closest);
    const float off_ray_squared_distance =
        (p_voxel_center_C - p_voxel_center_C.dot(closest_ray) * closest_ray)
            .squaredNorm();
    if (off_ray_squared_distance >
        nearest_interpolation_max_allowable_squared_dist_to_ray_m) {
      return false;
    }
  }

  if (u_px_closest_ptr != nullptr) {
    *u_px_closest_ptr = u_px_closest;
  }
  return true;
}

bool operator==(const Sonar3D& lhs, const Sonar3D& rhs) {
  constexpr float kEps = std::numeric_limits<float>::epsilon();
  return lhs.width_ == rhs.width_ && lhs.height_ == rhs.height_ &&
         lhs.min_valid_range_m_ == rhs.min_valid_range_m_ &&
         std::fabs(lhs.horizontal_fov_rad_ - rhs.horizontal_fov_rad_) < kEps &&
         std::fabs(lhs.vertical_fov_rad_ - rhs.vertical_fov_rad_) < kEps &&
         lhs.linear_interpolation_max_allowable_difference_vox_ ==
             rhs.linear_interpolation_max_allowable_difference_vox_ &&
         lhs.nearest_interpolation_max_allowable_dist_to_ray_vox_ ==
             rhs.nearest_interpolation_max_allowable_dist_to_ray_vox_;
}

std::ostream& operator<<(std::ostream& os, const Sonar3D& sonar) {
  constexpr float kRadToDegrees = 180.0f / M_PI;
  os << "Sonar3D with intrinsics:\n"
     << "\twidth: " << sonar.width() << "\n"
     << "\theight: " << sonar.height() << "\n"
     << "\thorizontal_fov_deg: " << sonar.horizontal_fov_rad() * kRadToDegrees
     << "\n"
     << "\tvertical_fov_deg: " << sonar.vertical_fov_rad() * kRadToDegrees
     << "\n"
     << "\tmin_valid_range_m: " << sonar.min_valid_range_m() << "\n";
  return os;
}

}  // namespace nvblox
