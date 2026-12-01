"""Integration tests for Blender Physics and Inertia."""

from __future__ import annotations

from typing import Any

import bpy

from tests.blender_test_utils import (
    create_mesh_object,
    safe_get_linkforge,
    safe_get_linkforge_scene,
    safe_update,
)


class TestPhysicsInertiaIntegration:
    def test_inertia_calculation_primitive_box(self, blender_clean_scene) -> None:
        """Verify inertia calculation for a primitive box matches theory."""
        scene = bpy.context.scene
        lf_scene = safe_get_linkforge_scene(scene)
        lf_scene.robot_name = "multi_collision_bot"
        ops: Any = bpy.ops

        ops.linkforge.add_empty_link()
        link_obj = bpy.context.active_object
        assert link_obj is not None, "Failed to create or set active link frame"
        assert link_obj.name == "base_link"
        lf = safe_get_linkforge(link_obj)
        lf.mass = 1.0

        vis = create_mesh_object("box_visual", scene=scene, with_cube=True)
        vis.parent = link_obj
        vis.select_set(True)

        # Mass = 1.0kg, Side = 2.0m
        # Ixx = m * (y^2 + z^2) / 12 = 1.0 * (4 + 4) / 12 = 8/12 = 0.666...

        safe_update()

        res = ops.linkforge.calculate_inertia()
        assert res == {"FINISHED"}

        assert abs(lf.inertia_ixx - 0.666666) < 1e-4
        assert abs(lf.inertia_iyy - 0.666666) < 1e-4
        assert abs(lf.inertia_izz - 0.666666) < 1e-4

    def test_collision_mesh_generation_convex_hull(self, blender_clean_scene) -> None:
        """Verify that convex hull collision generation works and parents correctly."""
        scene = bpy.context.scene
        lf_scene = safe_get_linkforge_scene(scene)
        lf_scene.robot_name = "multi_collision_bot"
        ops: Any = bpy.ops
        ops.linkforge.add_empty_link()
        link_obj = bpy.context.active_object
        assert link_obj is not None
        assert link_obj.name == "base_link"

        vis = create_mesh_object("base_visual", scene=scene, with_cube=True)
        vis.parent = link_obj
        # Select visual mesh and generate collision
        if bpy.context.view_layer is not None:
            bpy.context.view_layer.objects.active = vis
        else:
            bpy.context.active_object = vis
        vis.select_set(True)
        safe_update()

        res = ops.linkforge.generate_collision()
        assert res == {"FINISHED"}

        collision_obj = next((c for c in link_obj.children if "_collision" in c.name), None)
        assert collision_obj is not None
        assert collision_obj.type == "MESH"
        assert collision_obj.parent == link_obj
        assert collision_obj.display_type == "WIRE"

    def test_multi_collision_combined_inertia_and_cog(self, blender_clean_scene) -> None:
        """Verify issue #337: 4 symmetric collisions combine CoG and inertia properly."""
        import pytest
        from linkforge.blender.adapters.blender_to_core import scene_to_robot
        from linkforge.blender.adapters.context import BlenderContext

        scene = bpy.context.scene
        lf_scene = safe_get_linkforge_scene(scene)
        lf_scene.robot_name = "multi_collision_bot"
        ops: Any = bpy.ops

        ops.linkforge.add_empty_link()
        link_obj = bpy.context.active_object
        assert link_obj is not None
        lf = safe_get_linkforge(link_obj)
        lf.mass = 100.0
        lf.use_auto_inertia = True

        offsets = [
            (1.2, 0.0, 2.5),
            (1.2, 2.5, 0.0),
            (1.2, 0.0, -2.5),
            (1.2, -2.5, 0.0),
        ]
        for idx, offset in enumerate(offsets):
            col = create_mesh_object(f"base_link_collision_{idx}", scene=scene, with_cube=True)
            col.parent = link_obj
            col.location = offset

        if bpy.context.view_layer is not None:
            bpy.context.view_layer.objects.active = link_obj
        link_obj.select_set(True)
        safe_update()

        # 1. Calculate Inertia button populates combined CoG (1.2, 0, 0) and parallel-axis tensor
        res = ops.linkforge.calculate_inertia()
        assert res == {"FINISHED"}
        assert tuple(lf.inertia_origin_xyz) == pytest.approx((1.2, 0.0, 0.0), abs=1e-4)
        # Each 2x2x2 cube has mass 25kg -> local I = 25*(4+4)/12 = 16.6667
        # 4 cubes at r=2.5 in YZ plane:
        # Ixx gets 4 * 25 * 2.5^2 = 625.0 -> total Ixx = 4*16.6667 + 625 = 691.6667
        # Iyy and Izz each get 2 * 25 * 2.5^2 = 312.5 -> total = 66.6667 + 312.5 = 379.1667
        assert lf.inertia_ixx == pytest.approx(691.6667, rel=1e-3)
        assert lf.inertia_iyy == pytest.approx(379.1667, rel=1e-3)
        assert lf.inertia_izz == pytest.approx(379.1667, rel=1e-3)

        # 2. Export (with use_auto_inertia=True) matches the button calculation
        robot, _ = scene_to_robot(BlenderContext(bpy))
        exported_link = robot.get_link("base_link")
        assert exported_link is not None and exported_link.inertial is not None
        assert exported_link.inertial.origin.xyz.to_tuple() == pytest.approx(
            (1.2, 0.0, 0.0), abs=1e-4
        )
        assert exported_link.inertial.inertia.ixx == pytest.approx(lf.inertia_ixx, rel=1e-4)
        assert exported_link.inertial.inertia.iyy == pytest.approx(lf.inertia_iyy, rel=1e-4)
        assert exported_link.inertial.inertia.izz == pytest.approx(lf.inertia_izz, rel=1e-4)

    def test_auto_inertia_toggle_populates_manual_fields(self, blender_clean_scene) -> None:
        """Verify unchecking use_auto_inertia pre-fills manual tensor and CoG fields."""
        import pytest

        scene = bpy.context.scene
        lf_scene = safe_get_linkforge_scene(scene)
        lf_scene.robot_name = "multi_collision_bot"
        ops: Any = bpy.ops

        ops.linkforge.add_empty_link()
        link_obj = bpy.context.active_object
        assert link_obj is not None
        lf = safe_get_linkforge(link_obj)
        lf.mass = 4.0
        lf.use_auto_inertia = True

        col = create_mesh_object("base_link_collision", scene=scene, with_cube=True)
        col.parent = link_obj
        col.location = (0.5, -0.25, 0.0)
        safe_update()

        assert lf.use_auto_inertia is True
        lf.use_auto_inertia = False

        assert tuple(lf.inertia_origin_xyz) == pytest.approx((0.5, -0.25, 0.0), abs=1e-4)
        # 4kg 2x2x2 cube -> 4 * (4+4)/12 = 2.6667
        assert lf.inertia_ixx == pytest.approx(2.6667, rel=1e-3)
