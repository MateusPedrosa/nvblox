

Visual Sensors
==============

``nvblox`` supports :ref:`camera`, :ref:`lidar` and :ref:`sonar-3d` sensors. It is also possible to extend the library to :ref:`extending-nvblox-to-support-other-sensors`.

.. _camera:

Camera
------

The camera sensor is modeled as a **pinhole camera** operating in the
**computer vision coordinate frame**, defined as:

- **Z-axis**: Forward (optical axis)
- **X-axis**: Right (along the image width)
- **Y-axis**: Down (along the image height)

The corresponding depth images store **Z-values**, i.e. distances along the camera's Z-axis.

A 3D point :math:`P = (X, Y, Z)` in camera coordinates projects to pixel coordinates
:math:`(u, v)` using the pinhole model:

.. math::

   u = f_x \frac{X}{Z} + c_x \\
   v = f_y \frac{Y}{Z} + c_y

where :math:`Z` is the depth value stored in the depth image, and the camera intrinsics are defined in the table below:

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Notation
     - Parameter name in :nvblox_code_link:`<nvblox/include/nvblox/sensors/camera.h>`.
     - Description
   * - :math:`f_x`
     - ``fu``
     - Focal length in the u (width) direction [px]
   * - :math:`f_y`
     - ``fv``
     - Focal length in the v (height) direction [px]
   * - :math:`c_x`
     - ``cu``
     - Principal point offset in the u (width) direction [px]
   * - :math:`c_y`
     - ``cv``
     - Principal point offset in the v (height) direction [px]


.. _lidar:

LiDAR
-----

The LiDAR sensor is parameterized using spherical coordinates with **range** :math:`r`,
**azimuth** :math:`\phi` (horizontal angle), and **polar angle** :math:`\alpha` (vertical angle measured from the +Z axis).

The LiDAR sensor operates in the
**standard robotics coordinate frame**, defined as:

- **X-axis**: Forward (:math:`\phi = 0^\circ`, :math:`\alpha = 90^\circ`)
- **Y-axis**: Left
- **Z-axis**: Up

A 3D point :math:`P = (X, Y, Z)` in LiDAR coordinates converts to spherical coordinates using:

.. math::

   r = \sqrt{X^2 + Y^2 + Z^2} \\
   \phi = \operatorname{atan2}(Y, X) \\
   \alpha = \arccos\!\left(\frac{Z}{r}\right)

where :math:`r` is the radial distance stored as depth at image coordinate :math:`(u,v)`. The depth image coordinates are otained by applying the LiDAR intrisics to the spherical coordinates:

.. math::

   u = (\phi - \phi_{\text{start}}) \cdot \frac{N_\phi}{2\pi} \\
   v = (\alpha - \alpha_{\text{start}}) \cdot \frac{N_\alpha - 1}{\text{vfov}}

with intrinsic parameters defined in the table below:

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Notation
     - Parameter name in :nvblox_code_link:`<nvblox/include/nvblox/sensors/lidar.h>`.
     - Description
   * - :math:`N_\phi`
     - ``num_azimuth_divisions``
     - Number of azimuth divisions (range image width)
   * - :math:`N_\alpha`
     - ``num_elevation_divisions``
     - Number of elevation divisions (range image height)
   * - :math:`\phi_{\text{start}}`
     - ``start_azimuth_angle_rad``
     - Starting azimuth angle for image mapping [rad]
   * - :math:`\alpha_{\text{start}}`
     - ``start_polar_angle_rad``
     - Starting polar angle (from +Z) for image mapping [rad]
   * - :math:`\text{vfov}`
     - ``vertical_fov_rad``
     - Vertical field of view [rad]

.. _sonar-3d:

3D Sonar
--------

The 3D sonar sensor models a 3D imaging sonar: it measures one **range** :math:`r` per beam, and
its beams form an evenly spaced grid of **azimuth** :math:`\theta` and **elevation**
:math:`\varphi` angles, as in the Water Linked Sonar 3D-15. Each pixel of its depth image holds
the range along one beam. Sonars that measure a single fan of beams (multibeam echosounders,
profilers) or intensity without elevation (forward-looking imaging sonars) do not fit this model.

The sonar operates in a **forward-right-down coordinate frame**:

- **X-axis**: Forward (:math:`\theta = 0^\circ`, :math:`\varphi = 0^\circ`)
- **Y-axis**: Right (:math:`\theta > 0`)
- **Z-axis**: Down (:math:`\varphi > 0`)

Because the field of view is symmetric, a forward-left-up frame works too; only the order of
the image's columns and rows changes. A 3D point :math:`P = (X, Y, Z)` converts to spherical
coordinates using:

.. math::

   r = \sqrt{X^2 + Y^2 + Z^2} \\
   \theta = \operatorname{atan2}(Y, X) \\
   \varphi = \operatorname{atan2}\!\left(Z, \sqrt{X^2 + Y^2}\right)

The first and last beams lie on the edges of the field of view, so the image coordinates are

.. math::

   u = \left(\theta + \frac{\Theta}{2}\right) \cdot \frac{W - 1}{\Theta} + \frac{1}{2} \\
   v = \left(\varphi + \frac{\Phi}{2}\right) \cdot \frac{H - 1}{\Phi} + \frac{1}{2}

where the :math:`\frac{1}{2}` places the beams at the pixel centres, as for the other sensors.
The intrinsic parameters are:

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Notation
     - Parameter name in :nvblox_code_link:`<nvblox/include/nvblox/sensors/sonar_3d.h>`.
     - Description
   * - :math:`W`
     - ``width``
     - Number of beams in azimuth (depth image width)
   * - :math:`H`
     - ``height``
     - Number of beams in elevation (depth image height)
   * - :math:`\Theta`
     - ``horizontal_fov_rad``
     - Angle between the first and last column [rad], below :math:`\pi`
   * - :math:`\Phi`
     - ``vertical_fov_rad``
     - Angle between the first and last row [rad], below :math:`\pi`

Unlike the LiDAR's, the sonar's view bounds follow its orientation, so it can be tilted freely.
Its depth image is interpolated like a LiDAR's. The sonar is integrated by the mapper's LiDAR
integrators, so it uses their parameters, e.g.
``lidar_projective_integrator_max_integration_distance_m``. For the same reason, one mapper
cannot integrate both a LiDAR and a 3D sonar: they would share a viewpoint cache, which aborts on
the second sensor type.

.. _extending-nvblox-to-support-other-sensors:

Extending nvblox to support other sensors
-----------------------------------------
For advanced users, it is possible to extend ``nvblox`` to support other sensors by implementing the interface defined in :nvblox_code_link:`<nvblox/include/nvblox/sensors/sensor.h>`.
For more details, see :nvblox_code_link:`<nvblox/include/nvblox/sensors/camera.h>`
and :nvblox_code_link:`<nvblox/include/nvblox/sensors/lidar.h>`.
Your sensor class must inherit from ``SensorBase`` and implement all methods checked by the ``is_sensor_interface`` trait.
Note that this can be done without modifying the core library.

Template Instantiations
~~~~~~~~~~~~~~~~~~~~~~~
After implementing your sensor class, you must provide explicit template instantiations for certain functions that are using them. Follow the pattern in :nvblox_code_link:`<nvblox/src/integrators/instantiations/camera_inst.cu>` and link with your own instantiations file when building your project.

Some implementation notes:
~~~~~~~~~~~~~~~~~~~~~~~~~~

- **Depth Representation**: Implement ``getDepth()`` to return the appropriate distance metric for your sensor (e.g., Euclidean distance for LiDAR, Z-distance for cameras).

- **Interpolation**: The ``interpolateDepthImage()`` method should handle sensor-specific interpolation logic, including discontinuity detection and ray-distance validation.

- **CUDA Compatibility**: All methods must be callable from both host and device code using ``__host__ __device__`` qualifiers.

- **Build Integration**: Add your instantiation file to the appropriate build target to ensure it gets compiled and linked.
