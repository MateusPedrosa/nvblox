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

#include <ostream>

#include "nvblox/core/types.h"
#include "nvblox/sensors/image.h"
#include "nvblox/sensors/sensor.h"

namespace nvblox {

/// A 3D imaging sonar: one range per beam, with the beams on an evenly spaced
/// grid of azimuth and elevation angles (e.g. the Water Linked Sonar 3D-15).
/// The depth image holds the range along each beam, one pixel per beam.
///
/// Not for sonars that measure a single fan of beams (multibeam echosounders,
/// profilers) or that give intensity without elevation (forward-looking
/// imaging sonars).
///
/// Frame: x forward (the centre beam), y right, z down. Azimuth is positive
/// towards +y and elevation towards +z. Because the field of view is symmetric,
/// the model also works if y and z point the other way; only the order of the
/// columns and rows of the image changes.
///
/// The first and last beams lie on the edges of the field of view:
///   azimuth(u)   = -horizontal_fov / 2 + u * horizontal_fov / (width - 1)
///   elevation(v) = -vertical_fov / 2   + v * vertical_fov / (height - 1)
/// for pixel indices u (column) and v (row). Like other nvblox sensors, the
/// centre of pixel (u, v) has image plane coordinates (u + 0.5, v + 0.5).
///
/// The 3D sonar is integrated like a LiDAR (sensor_modality() is kLidar), so it
/// uses the mapper's LiDAR integrators and their parameters, e.g.
/// lidar_projective_integrator_max_integration_distance_m. For the same reason,
/// one mapper cannot integrate both a LiDAR and a 3D sonar (their shared
/// viewpoint cache aborts on the second sensor type).
class Sonar3D : public SensorBase {
 public:
  __host__ __device__ inline Sonar3D() = default;
  __host__ __device__ inline ~Sonar3D() = default;

  /// @param width Number of beams in azimuth (image columns), at least 2.
  /// @param height Number of beams in elevation (image rows), at least 2.
  /// @param horizontal_fov_rad Angle between the first and last column, less
  /// than pi.
  /// @param vertical_fov_rad Angle between the first and last row, less than
  /// pi.
  /// @param min_valid_range_m Minimum valid range in meters.
  __host__ __device__ inline Sonar3D(int width, int height,
                                     float horizontal_fov_rad,
                                     float vertical_fov_rad,
                                     float min_valid_range_m);

  /// Returns if the point is far enough from the sensor
  __host__ __device__ inline bool isInValidRange(const Vector3f& p_C) const;

  /// Projects a 3D point to the (floating-point) image plane
  __host__ __device__ inline bool project(
      const Vector3f& p_C, Vector2f* u_C, const float unused = -1.F,
      const bool check_viewport = true) const;

  /// Projects a 3D point to the (index-based) image plane
  __host__ __device__ inline bool project(
      const Vector3f& p_C, Index2D* u_C, const float unused = -1.F,
      const bool check_viewport = true) const;

  /// Gets the depth of a point: its range
  __host__ __device__ inline float getDepth(const Vector3f& p_C) const;

  /// Back projection (image plane point to 3D point)
  __host__ __device__ inline Vector3f unprojectFromImagePlaneCoordinates(
      const Vector2f& u_C, const float depth) const;
  __host__ __device__ inline Vector3f unprojectFromPixelIndices(
      const Index2D& u_C, const float depth) const;

  /// Back projection (image plane point to normalized ray)
  __host__ __device__ inline Vector3f vectorFromImagePlaneCoordinates(
      const Vector2f& u_C) const;
  __host__ __device__ inline Vector3f vectorFromPixelIndices(
      const Index2D& u_C) const;

  /// Conversions between pixel indices and image plane coordinates
  __host__ __device__ inline Vector2f pixelIndexToImagePlaneCoordsOfCenter(
      const Index2D& u_C) const;
  __host__ __device__ inline Index2D imagePlaneCoordsToPixelIndex(
      const Vector2f& u_C) const;

  /// Bounding box of everything the sonar sees up to max_depth, in the layer
  /// frame. Unlike the LiDAR's, it follows the sonar's orientation.
  __host__ inline AxisAlignedBoundingBox getViewAABB(
      const Transform& T_L_C,
      const float,  // for compatibility with camera interface
      const float max_depth) const;

  /// Interpolation of the depth image. Currently the same as the LiDAR's:
  /// bilinear, unless the four beams around the point differ too much in
  /// range, in which case the nearest beam is used if the voxel is close to its
  /// centre line.
  __host__ __device__ inline bool interpolateDepthImage(
      const DepthImageConstView frame, const Vector2f& u_px,
      const Vector3f& p_voxel_center_C, const float voxel_size,
      float* image_value, Index2D* u_px_closest_ptr = nullptr) const;

  __host__ __device__ inline int width() const { return width_; }
  __host__ __device__ inline int height() const { return height_; }
  __host__ __device__ inline int cols() const { return width_; }
  __host__ __device__ inline int rows() const { return height_; }
  __host__ __device__ inline int numel() const { return width_ * height_; }
  __host__ __device__ inline float horizontal_fov_rad() const {
    return horizontal_fov_rad_;
  }
  __host__ __device__ inline float vertical_fov_rad() const {
    return vertical_fov_rad_;
  }
  __host__ __device__ inline float min_valid_range_m() const {
    return min_valid_range_m_;
  }

  /// Get the sensor modality identifier
  /// @return kLidar, so that the sonar uses the LiDAR integrators.
  __host__ __device__ static constexpr SensorModality sensor_modality() {
    return SensorModality::kLidar;
  }

  /// Interpolation parameters, as for the LiDAR
  __host__ __device__ float linear_interpolation_max_allowable_difference_vox()
      const {
    return linear_interpolation_max_allowable_difference_vox_;
  }
  __host__ __device__ void linear_interpolation_max_allowable_difference_vox(
      const float value) {
    linear_interpolation_max_allowable_difference_vox_ = value;
  }
  __host__ __device__ float
  nearest_interpolation_max_allowable_dist_to_ray_vox() const {
    return nearest_interpolation_max_allowable_dist_to_ray_vox_;
  }
  __host__ __device__ void nearest_interpolation_max_allowable_dist_to_ray_vox(
      const float value) {
    nearest_interpolation_max_allowable_dist_to_ray_vox_ = value;
  }

  /// Equality
  __host__ inline friend bool operator==(const Sonar3D& lhs,
                                         const Sonar3D& rhs);

 private:
  int width_ = 0;
  int height_ = 0;
  float horizontal_fov_rad_ = 0.F;
  float vertical_fov_rad_ = 0.F;
  float min_valid_range_m_ = 1e-3F;
  float min_valid_range_squared_m_ = 1e-6F;

  // Dependent parameters
  float rads_per_pixel_azimuth_ = 0.F;
  float rads_per_pixel_elevation_ = 0.F;
  float azimuth_pixels_per_rad_ = 0.F;
  float elevation_pixels_per_rad_ = 0.F;

  // Interpolation parameters
  float linear_interpolation_max_allowable_difference_vox_ = 2.0f;
  float nearest_interpolation_max_allowable_dist_to_ray_vox_ = 0.5f;
};

__host__ inline bool operator==(const Sonar3D& lhs, const Sonar3D& rhs);

__host__ inline std::ostream& operator<<(std::ostream& os,
                                         const Sonar3D& sonar);

}  // namespace nvblox

#include "nvblox/sensors/internal/impl/sonar_3d_impl.h"
