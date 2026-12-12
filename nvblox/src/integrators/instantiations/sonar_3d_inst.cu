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

#include "nvblox/integrators/internal/instantiate_sensor.cuh"
#include "nvblox/sensors/sonar_3d.h"

NVBLOX_INSTANTIATE_SENSOR(Sonar3D)
