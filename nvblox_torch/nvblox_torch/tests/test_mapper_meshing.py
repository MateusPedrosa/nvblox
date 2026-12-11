#
# Copyright (c) 2024 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
# property and proprietary rights in and to this material, related
# documentation and any modifications thereto. Any use, reproduction,
# disclosure or distribution of this material and related documentation
# without an express license agreement from NVIDIA CORPORATION or
# its affiliates is strictly prohibited.
#

from typing import Dict, Set, Tuple

import torch

from nvblox_torch.mapper import Mapper
from nvblox_torch.mesh import Mesh, ColorMesh
from nvblox_torch.sensor import Sensor

from .helpers.scene_utils import get_single_sphere_scene, are_vertices_on_sphere


def test_mapper_mesh_retrieval() -> None:
    # Get test scene
    aabb_dim = 5.5
    center = [0.0, 0.0, 0.0]
    radius = 1.0
    mapper = get_single_sphere_scene(center=center, radius=radius, aabb_dim=aabb_dim)

    # Generate the mesh
    mapper.update_color_mesh(0)

    # Get the vertices and check
    mesh = mapper.get_color_mesh()

    # Check that all mesh vertices are very close to lying on a sphere.
    assert are_vertices_on_sphere(mesh.vertices(), radius)


def split_into_blocks(mesh: Mesh) -> Dict[Tuple[int, ...], Tuple[torch.Tensor, torch.Tensor]]:
    """Returns the vertices and the (block-local) triangles of each block, by block index."""
    vertices, triangles = mesh.vertices().cpu(), mesh.triangles().cpu()
    v = mesh.vertex_block_offsets().tolist()
    t = mesh.triangle_block_offsets().tolist()
    assert v[-1] == len(vertices) and t[-1] == len(triangles)
    return {
        tuple(index): (vertices[v[i]:v[i + 1]].clone(), triangles[t[i]:t[i + 1]] - v[i])
        for i, index in enumerate(mesh.block_indices().tolist())
    }


def test_updated_color_mesh() -> None:
    """Applying the updates one by one has to give the same mesh as requesting the whole mesh."""
    height, width = 120, 160
    sensor = Sensor.from_camera(fu=150.0, fv=150.0, cu=80.0, cv=60.0, width=width, height=height)
    mapper = Mapper(voxel_sizes_m=0.05)
    mirror = {}

    def add_frame(depth: torch.Tensor, x: float) -> None:
        # The camera has to move between frames. Otherwise, nvblox reuses the last frame's blocks.
        pose = torch.eye(4)
        pose[0, 3] = x
        mapper.add_depth_frame(depth.cuda(), pose, sensor)

    def non_empty(blocks: Dict) -> Set:
        return {index for index, (vertices, _) in blocks.items() if len(vertices) > 0}

    def update() -> Dict:
        mapper.update_color_mesh()
        blocks = split_into_blocks(mapper.get_updated_color_mesh())
        mirror.update(blocks)
        whole = split_into_blocks(mapper.get_color_mesh())
        assert non_empty(mirror) == non_empty(whole)
        for k, (vertices, triangles) in whole.items():
            assert torch.equal(vertices, mirror[k][0]) and torch.equal(triangles, mirror[k][1])
        return blocks

    # A wall seen by the left half of the image, then by the right half.
    for i, half in enumerate((slice(0, width // 2), slice(width // 2, width))):
        depth = torch.zeros(height, width)
        depth[:, half] = 2.0
        add_frame(depth, x=0.01 * i)
        num_new_blocks = len(update())
        assert 0 < num_new_blocks <= len(mirror)
    assert num_new_blocks < len(mirror)

    # Nothing changed.
    for _ in range(2):
        assert len(update()) == 0

    # Looking through the wall: blocks whose surface disappears have to be reported, as empty.
    num_empty = 0
    for i in range(20):
        add_frame(torch.full((height, width), 4.0), x=0.01 * i)
        num_empty += sum(len(vertices) == 0 for vertices, _ in update().values())
    assert num_empty > 0


def test_empty_mesh_blocks() -> None:
    mesh = ColorMesh()
    assert mesh.block_indices().shape == torch.Size([0, 3])
    assert mesh.vertex_block_offsets().tolist() == [0]
    assert mesh.triangle_block_offsets().tolist() == [0]
