# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from pathlib import Path
import tempfile
import unittest

import bpy


class TestMMDRenderToonAlpha(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.obj = bpy.data.objects["Cube"]
        bpy.ops.object.select_all(action="DESELECT")
        self.obj.select_set(True)
        bpy.context.view_layer.objects.active = self.obj
        self.material = bpy.data.materials.new("Toon Alpha Test")
        self.obj.data.materials.append(self.material)
        self.material.use_nodes = True
        self.tree = self.material.node_tree
        self.tree.nodes.clear()
        self.output = self.tree.nodes.new("ShaderNodeOutputMaterial")
        self.output.is_active_output = True
        self.principled = self.tree.nodes.new("ShaderNodeBsdfPrincipled")
        self.base = self.tree.nodes.new("ShaderNodeTexImage")
        self.base.name = "PMX Base Texture"
        self.tree.links.new(self.principled.outputs["BSDF"], self.output.inputs["Surface"])

    def _apply(self):
        return bpy.ops.wm.mmd_basic_toon_setup("EXEC_DEFAULT", action="CREATE")

    def _repair(self):
        return bpy.ops.wm.mmd_toon_alpha_repair("EXEC_DEFAULT")

    def _clean(self):
        return bpy.ops.wm.mmd_basic_toon_setup("EXEC_DEFAULT", action="CLEAN")

    def _node(self, name):
        return self.tree.nodes.get(name)

    def _surface_source(self):
        links = self.output.inputs["Surface"].links
        self.assertEqual(len(links), 1)
        return links[0].from_node

    @staticmethod
    def _warnings(start=0):
        return [
            report.message
            for report in tuple(bpy.context.window_manager.reports)[start:]
            if report.type == "WARNING"
        ]

    @staticmethod
    def _link_state(tree):
        return tuple(
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in tree.links
        )

    def _assert_wired(self, alpha_source):
        mix = self._node("MMD Toon Alpha Mix")
        transparent = self._node("MMD Toon Transparent")
        self.assertIsNotNone(mix)
        self.assertIsNotNone(transparent)
        self.assertEqual(self._surface_source().name, mix.name)
        self.assertEqual(mix.inputs["Shader"].links[0].from_node.name, transparent.name)
        self.assertEqual(mix.inputs["Shader_001"].links[0].from_node.name, "基础三渲二")
        fac = mix.inputs["Fac"].links[0]
        self.assertEqual(fac.from_node.name, alpha_source.name)
        self.assertEqual(len(self.output.inputs["Surface"].links), 1)

    def _assert_clean(self):
        self.assertIsNone(self._node("基础三渲二"))
        self.assertIsNone(self._node("MMD Toon Alpha Mix"))
        self.assertIsNone(self._node("MMD Toon Transparent"))
        self.assertIsNone(self._node("MMD Toon Alpha Value"))
        self.assertIsNone(self._node("MMD Toon Frame"))
        self.assertEqual(self._surface_source().name, self.principled.name)

    def _assert_framed(self):
        frame = self._node("MMD Toon Frame")
        self.assertIsNotNone(frame)
        self.assertEqual(frame.type, "FRAME")
        frames = [node for node in self.tree.nodes if node.name == "MMD Toon Frame"]
        self.assertEqual(len(frames), 1)
        group = self._node("基础三渲二")
        self.assertIsNotNone(group)
        self.assertEqual(group.parent.name, frame.name)
        mix = self._node("MMD Toon Alpha Mix")
        if mix is not None:
            self.assertEqual(mix.parent.name, frame.name)
            self.assertLess(group.location.x, mix.location.x)
        transparent = self._node("MMD Toon Transparent")
        if transparent is not None:
            self.assertEqual(transparent.parent.name, frame.name)
            self.assertLess(transparent.location.y, group.location.y)
        value = self._node("MMD Toon Alpha Value")
        if value is not None:
            self.assertEqual(value.parent.name, frame.name)
            self.assertGreater(value.location.y, group.location.y)

    def _use_emission_surface(self):
        self.tree.nodes.remove(self.principled)
        emission = self.tree.nodes.new("ShaderNodeEmission")
        emission.name = "Original Emission"
        self.tree.links.new(self.base.outputs["Color"], emission.inputs["Color"])
        self.tree.links.new(emission.outputs["Emission"], self.output.inputs["Surface"])
        return emission

    def test_rgb_texture_uses_principled_default_alpha(self):
        image = bpy.data.images.new("RGB", 2, 2, alpha=False)
        image.pixels = [1.0] * (2 * 2 * 4)
        self.base.image = image
        self.principled.inputs["Alpha"].default_value = 0.35
        self.material.blend_method = "HASHED"

        self.assertEqual(self._apply(), {"FINISHED"})
        value = self._node("MMD Toon Alpha Value")
        self.assertIsNotNone(value)
        self.assertAlmostEqual(value.outputs[0].default_value, 0.35, places=6)
        self._assert_wired(value)
        self._assert_framed()
        self.assertEqual(self.material.blend_method, "HASHED")

        self.assertEqual(self._repair(), {"FINISHED"})
        self.assertEqual(self.material.blend_method, "BLEND")
        self.assertEqual(self.material.surface_render_method, "BLENDED")
        self.assertEqual(self._repair(), {"FINISHED"})
        self.assertEqual(self.material.blend_method, "BLEND")
        self.assertEqual(self.material.surface_render_method, "BLENDED")
        mix_nodes = [node for node in self.tree.nodes if node.name == "MMD Toon Alpha Mix"]
        self.assertEqual(len(mix_nodes), 1)
        self._assert_framed()

        self.assertEqual(self._clean(), {"FINISHED"})
        self._assert_clean()
        self.assertEqual(self.material.blend_method, "HASHED")
        self.assertEqual(self.material.surface_render_method, "DITHERED")

    def test_rgba_texture_preserves_linked_alpha(self):
        image = bpy.data.images.new("RGBA", 2, 2, alpha=True)
        image.pixels = [1.0] * (2 * 2 * 4)
        self.base.image = image
        self.tree.links.new(self.base.outputs["Alpha"], self.principled.inputs["Alpha"])
        self.material.blend_method = "BLEND"

        self.assertEqual(self._apply(), {"FINISHED"})
        self._assert_wired(self.base)
        self.assertIsNone(self._node("MMD Toon Alpha Value"))
        self.assertEqual(self._repair(), {"FINISHED"})

    def test_missing_texture_uses_principled_default_alpha(self):
        self.principled.inputs["Alpha"].default_value = 0.6

        self.assertEqual(self._apply(), {"FINISHED"})
        value = self._node("MMD Toon Alpha Value")
        self.assertIsNotNone(value)
        self.assertAlmostEqual(value.outputs[0].default_value, 0.6, places=6)
        self._assert_wired(value)

    def test_principled_alpha_link_is_authoritative(self):
        value = self.tree.nodes.new("ShaderNodeValue")
        value.outputs[0].default_value = 0.4
        multiply = self.tree.nodes.new("ShaderNodeMath")
        multiply.operation = "MULTIPLY"
        multiply.inputs[1].default_value = 0.5
        self.tree.links.new(value.outputs[0], multiply.inputs[0])
        self.tree.links.new(multiply.outputs[0], self.principled.inputs["Alpha"])

        self.assertEqual(self._apply(), {"FINISHED"})
        self._assert_wired(multiply)
        self.assertIsNone(self._node("MMD Toon Alpha Value"))

    def test_image_alpha_fallback_requires_real_alpha_channel(self):
        image = bpy.data.images.new("RGB Fallback", 2, 2, alpha=False)
        image.pixels = [1.0] * (2 * 2 * 4)
        self.base.image = image
        emission = self._use_emission_surface()

        self.assertEqual(self._apply(), {"FINISHED"})
        self.assertIsNone(self._node("MMD Toon Alpha Mix"))
        self.assertEqual(self._surface_source().name, "基础三渲二")
        self._assert_framed()
        self.assertEqual(self._apply(), {"FINISHED"})

        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertEqual(self._surface_source().name, emission.name)
        self.assertIsNone(self._node("基础三渲二"))

        image = bpy.data.images.new("RGBA Fallback", 2, 2, alpha=True)
        image.pixels = [1.0] * (2 * 2 * 4)
        self.base.image = image

        self.assertEqual(self._apply(), {"FINISHED"})
        self._assert_wired(self.base)
        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertEqual(self._surface_source().name, emission.name)

    def test_clean_restores_original_surface_after_reopen(self):
        self._use_emission_surface()
        self.assertEqual(self._apply(), {"FINISHED"})
        with tempfile.TemporaryDirectory() as directory:
            blend_path = Path(directory) / "toon_surface.blend"
            bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
            bpy.ops.wm.open_mainfile(filepath=str(blend_path))

        self.material = bpy.data.materials["Toon Alpha Test"]
        self.tree = self.material.node_tree
        self.output = next(
            node for node in self.tree.nodes
            if node.type == "OUTPUT_MATERIAL" and node.is_active_output
        )
        self._assert_framed()
        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertEqual(self._surface_source().name, "Original Emission")
        self.assertIsNone(self._node("基础三渲二"))

    def test_clean_restores_render_mode_after_reopen(self):
        image = bpy.data.images.new("RGB Mode", 2, 2, alpha=False)
        image.pixels = [1.0] * (2 * 2 * 4)
        self.base.image = image
        self.principled.inputs["Alpha"].default_value = 0.35
        self.material.blend_method = "HASHED"
        self.assertEqual(self._apply(), {"FINISHED"})
        self.assertEqual(self._repair(), {"FINISHED"})
        with tempfile.TemporaryDirectory() as directory:
            blend_path = Path(directory) / "toon_mode.blend"
            bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
            bpy.ops.wm.open_mainfile(filepath=str(blend_path))

        self.material = bpy.data.materials["Toon Alpha Test"]
        self.tree = self.material.node_tree
        self.output = next(
            node for node in self.tree.nodes
            if node.type == "OUTPUT_MATERIAL" and node.is_active_output
        )
        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertEqual(self._surface_source().type, "BSDF_PRINCIPLED")
        self.assertEqual(self.material.blend_method, "HASHED")
        self.assertEqual(self.material.surface_render_method, "DITHERED")

    def test_clean_keeps_toon_when_original_surface_source_is_missing(self):
        emission = self._use_emission_surface()
        self.assertEqual(self._apply(), {"FINISHED"})
        self.tree.nodes.remove(emission)
        unrelated = self.tree.nodes.new("ShaderNodeBsdfPrincipled")
        unrelated.name = "Unrelated Principled"

        with self.assertRaisesRegex(RuntimeError, "could not restore the original Surface"):
            self._clean()
        self.assertEqual(self._surface_source().name, "基础三渲二")
        self.assertIsNotNone(self._node("基础三渲二"))
        self._assert_framed()

    def test_clean_without_surface_record_uses_principled_fallback(self):
        self.assertEqual(self._apply(), {"FINISHED"})
        for key in (
                "mmd_toon_original_surface_output",
                "mmd_toon_original_surface_node",
                "mmd_toon_original_surface_socket"):
            if key in self.tree:
                del self.tree[key]

        self.assertEqual(self._clean(), {"FINISHED"})
        self._assert_clean()

    def test_clean_rejects_duplicate_toon_groups_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        duplicate = self.tree.nodes.new("ShaderNodeGroup")
        duplicate.node_tree = bpy.data.node_groups["基础三渲二"]
        before_links = self._link_state(self.tree)
        before_nodes = tuple(node.name for node in self.tree.nodes)
        before_properties = tuple(sorted(self.tree.keys()))

        with self.assertRaisesRegex(RuntimeError, "could not restore the original Surface"):
            self._clean()
        self.assertEqual(self._link_state(self.tree), before_links)
        self.assertEqual(tuple(node.name for node in self.tree.nodes), before_nodes)
        self.assertEqual(tuple(sorted(self.tree.keys())), before_properties)
        self.assertEqual(
            2, len([node for node in self.tree.nodes if node.type == "GROUP"]),
        )
        self._assert_framed()

    def test_clean_rejects_toon_group_id_mismatch_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        bpy.data.node_groups["基础三渲二"].name = "Old Toon Group"
        bpy.data.node_groups.new("基础三渲二", "ShaderNodeTree")
        before_links = self._link_state(self.tree)
        before_nodes = tuple(node.name for node in self.tree.nodes)
        before_properties = tuple(sorted(self.tree.keys()))

        with self.assertRaisesRegex(RuntimeError, "could not restore the original Surface"):
            self._clean()
        self.assertEqual(self._link_state(self.tree), before_links)
        self.assertEqual(tuple(node.name for node in self.tree.nodes), before_nodes)
        self.assertEqual(tuple(sorted(self.tree.keys())), before_properties)
        self._assert_framed()

    def test_apply_rejects_duplicate_toon_groups_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        duplicate = self.tree.nodes.new("ShaderNodeGroup")
        duplicate.node_tree = bpy.data.node_groups["基础三渲二"]
        before_links = self._link_state(self.tree)
        before_nodes = tuple(node.name for node in self.tree.nodes)
        before_properties = tuple(sorted(self.tree.keys()))

        with self.assertRaisesRegex(RuntimeError, "invalid basic toon setup"):
            self._apply()
        self.assertEqual(self._link_state(self.tree), before_links)
        self.assertEqual(tuple(node.name for node in self.tree.nodes), before_nodes)
        self.assertEqual(tuple(sorted(self.tree.keys())), before_properties)

    def test_apply_and_repair_reject_toon_group_id_mismatch(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        old_group = bpy.data.node_groups["基础三渲二"]
        old_group.name = "Old Toon Group"
        new_group = old_group.copy()
        new_group.name = "基础三渲二"
        before_links = self._link_state(self.tree)
        before_nodes = tuple(node.name for node in self.tree.nodes)
        before_properties = tuple(sorted(self.tree.keys()))

        with self.assertRaisesRegex(RuntimeError, "invalid basic toon setup"):
            self._apply()
        with self.assertRaisesRegex(RuntimeError, "invalid toon alpha node graph"):
            self._repair()
        self.assertEqual(self._link_state(self.tree), before_links)
        self.assertEqual(tuple(node.name for node in self.tree.nodes), before_nodes)
        self.assertEqual(tuple(sorted(self.tree.keys())), before_properties)

    def test_clean_warns_and_keeps_mode_for_legacy_file(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.material.blend_method = "BLEND"
        self.material.surface_render_method = "BLENDED"
        self.assertEqual(self._apply(), {"FINISHED"})
        for key in ("mmd_toon_original_blend_method", "mmd_toon_original_surface_render_method"):
            if key in self.tree:
                del self.tree[key]
        self.assertEqual(self._apply(), {"FINISHED"})
        report_start = len(tuple(bpy.context.window_manager.reports))

        self.assertEqual(self._clean(), {"FINISHED"})
        warnings = self._warnings(report_start)
        self.assertTrue(any(
            "could not restore the original render mode" in message and
            "keeping current render mode" in message
            for message in warnings
        ))
        self.assertEqual(self.material.blend_method, "BLEND")
        self.assertEqual(self.material.surface_render_method, "BLENDED")
        self._assert_clean()

    def test_clean_warns_for_legacy_non_blend_mode(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.material.blend_method = "HASHED"
        self.assertEqual(self._apply(), {"FINISHED"})
        for key in ("mmd_toon_original_blend_method", "mmd_toon_original_surface_render_method"):
            if key in self.tree:
                del self.tree[key]
        report_start = len(tuple(bpy.context.window_manager.reports))

        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertTrue(any(
            "could not restore the original render mode" in message
            for message in self._warnings(report_start)
        ))
        self.assertEqual(self.material.blend_method, "HASHED")
        self.assertEqual(self.material.surface_render_method, "DITHERED")
        self._assert_clean()

    def test_clean_new_apply_without_repair_has_no_legacy_warning(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.material.blend_method = "BLEND"
        self.assertEqual(self._apply(), {"FINISHED"})
        report_start = len(tuple(bpy.context.window_manager.reports))

        self.assertEqual(self._clean(), {"FINISHED"})
        self.assertFalse(any(
            "could not restore the original render mode" in message
            for message in self._warnings(report_start)
        ))
        self.assertEqual(self.material.blend_method, "BLEND")
        self.assertEqual(self.material.surface_render_method, "BLENDED")
        self._assert_clean()

    def test_apply_adopts_existing_toon_nodes_into_frame(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        frame = self._node("MMD Toon Frame")
        for name in ("基础三渲二", "MMD Toon Alpha Mix", "MMD Toon Transparent", "MMD Toon Alpha Value"):
            node = self._node(name)
            if node is not None:
                node.parent = None
        self.tree.nodes.remove(frame)

        self.assertEqual(self._apply(), {"FINISHED"})
        self._assert_framed()
        self.assertEqual(self._clean(), {"FINISHED"})
        self._assert_clean()

    def test_repair_adopts_existing_nodes_into_frame(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.material.blend_method = "BLEND"
        self.assertEqual(self._apply(), {"FINISHED"})
        for name in ("基础三渲二", "MMD Toon Alpha Mix", "MMD Toon Transparent", "MMD Toon Alpha Value"):
            node = self._node(name)
            if node is not None:
                node.parent = None
        self.tree.nodes.remove(self._node("MMD Toon Frame"))

        self.assertEqual(self._repair(), {"FINISHED"})
        self._assert_framed()
        for name in ("基础三渲二", "MMD Toon Alpha Mix", "MMD Toon Transparent", "MMD Toon Alpha Value"):
            node = self._node(name)
            if node is not None:
                node.parent = None
        self.assertEqual(self._repair(), {"FINISHED"})
        self._assert_framed()

    def test_apply_preflight_keeps_all_materials_unchanged_on_invalid_graph(self):
        second = self.material.copy()
        second.name = "Toon Alpha Test Second"
        self.obj.data.materials.append(second)
        self.principled.inputs["Alpha"].default_value = 0.35
        impostor = second.node_tree.nodes.new("ShaderNodeValue")
        impostor.name = "MMD Toon Alpha Mix"
        before_links = self._link_state(self.tree)
        before_nodes = tuple(node.name for node in self.tree.nodes)
        before_transform = bpy.context.scene.view_settings.view_transform
        before_look = bpy.context.scene.view_settings.look

        with self.assertRaisesRegex(RuntimeError, "invalid basic toon setup"):
            self._apply()
        self.assertEqual(self._link_state(self.tree), before_links)
        self.assertEqual(tuple(node.name for node in self.tree.nodes), before_nodes)
        self.assertEqual(impostor.type, "VALUE")
        self.assertIsNone(bpy.data.node_groups.get("基础三渲二"))
        self.assertEqual(bpy.context.scene.view_settings.view_transform, before_transform)
        self.assertEqual(bpy.context.scene.view_settings.look, before_look)

    def test_apply_without_pmx_mesh_does_not_create_group(self):
        self.base.name = "Unrelated Texture"
        with self.assertRaisesRegex(RuntimeError, "no PMX mesh found"):
            self._apply()
        self.assertIsNone(bpy.data.node_groups.get("基础三渲二"))
        self.assertIsNone(self._node("基础三渲二"))

    def test_clean_preflight_keeps_all_materials_unchanged_on_missing_source(self):
        second = self.material.copy()
        second.name = "Toon Alpha Test Second"
        self.obj.data.materials.append(second)
        self.principled.inputs["Alpha"].default_value = 0.35
        self.assertEqual(self._apply(), {"FINISHED"})
        second_tree = second.node_tree
        second_tree.nodes.remove(second_tree.nodes["Principled BSDF"])
        second_tree.nodes.new("ShaderNodeBsdfPrincipled")
        before_first_links = self._link_state(self.tree)
        before_second_links = self._link_state(second_tree)

        with self.assertRaisesRegex(RuntimeError, "could not restore the original Surface"):
            self._clean()
        self.assertEqual(self._link_state(self.tree), before_first_links)
        self.assertEqual(self._link_state(second_tree), before_second_links)
        self._assert_framed()
        self.assertIsNotNone(second_tree.nodes.get("MMD Toon Frame"))

    def test_repair_preflight_keeps_all_materials_unchanged_on_invalid_graph(self):
        second = self.material.copy()
        second.name = "Toon Alpha Test Second"
        self.obj.data.materials.append(second)
        self.principled.inputs["Alpha"].default_value = 0.35
        self.assertEqual(self._apply(), {"FINISHED"})
        second_tree = second.node_tree
        transparent = second_tree.nodes.get("MMD Toon Transparent")
        second_tree.nodes.remove(transparent)
        impostor = second_tree.nodes.new("ShaderNodeValue")
        impostor.name = "MMD Toon Transparent"
        self.material.blend_method = "HASHED"
        before = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]

        with self.assertRaisesRegex(RuntimeError, "invalid toon alpha node graph"):
            self._repair()
        self.assertEqual(self.material.blend_method, "HASHED")
        self.assertEqual(self.material.surface_render_method, "DITHERED")
        after = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]
        self.assertEqual(after, before)
        self._assert_framed()

    def test_repair_preflight_rejects_wrong_frame_type_across_materials(self):
        second = self.material.copy()
        second.name = "Toon Alpha Test Second"
        self.obj.data.materials.append(second)
        self.principled.inputs["Alpha"].default_value = 0.35
        self.assertEqual(self._apply(), {"FINISHED"})
        second_tree = second.node_tree
        second_tree.nodes.remove(second_tree.nodes["MMD Toon Frame"])
        impostor = second_tree.nodes.new("ShaderNodeValue")
        impostor.name = "MMD Toon Frame"
        self.material.blend_method = "HASHED"
        before = self._link_state(self.tree)

        with self.assertRaisesRegex(RuntimeError, "invalid toon alpha node graph"):
            self._repair()
        self.assertEqual(self.material.blend_method, "HASHED")
        self.assertEqual(self.material.surface_render_method, "DITHERED")
        self.assertEqual(self._link_state(self.tree), before)
        self.assertEqual(impostor.type, "VALUE")

    def test_active_material_output_is_repaired(self):
        inactive = self.tree.nodes.new("ShaderNodeOutputMaterial")
        inactive.location.x = 500
        self.output.is_active_output = True
        self.assertEqual(self._apply(), {"FINISHED"})
        mix = self._node("MMD Toon Alpha Mix")
        self.tree.links.remove(self.output.inputs["Surface"].links[0])
        self.tree.links.new(self._node("基础三渲二").outputs["颜色"], self.output.inputs["Surface"])
        self.assertEqual(inactive.inputs["Surface"].is_linked, False)

        self.assertEqual(self._repair(), {"FINISHED"})
        self._assert_wired(self._node("MMD Toon Alpha Value"))
        self.assertEqual(self._surface_source().name, mix.name)
        self.assertEqual(inactive.inputs["Surface"].is_linked, False)

    def test_broken_mix_is_repaired_despite_reserved_name(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        mix = self._node("MMD Toon Alpha Mix")
        self.tree.links.remove(mix.inputs["Shader"].links[0])
        self.assertEqual(self._repair(), {"FINISHED"})
        self._assert_wired(self._node("MMD Toon Alpha Value"))

    def test_invalid_repair_fails_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        transparent = self._node("MMD Toon Transparent")
        self.tree.nodes.remove(transparent)
        impostor = self.tree.nodes.new("ShaderNodeValue")
        impostor.name = "MMD Toon Transparent"
        before = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]

        with self.assertRaisesRegex(RuntimeError, "invalid toon alpha node graph"):
            self._repair()
        self.assertEqual(impostor.type, "VALUE")
        after = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]
        self.assertEqual(after, before)

    def test_missing_active_output_fails_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        self.tree.nodes.remove(self.output)
        before = [link.from_node.name for link in self.tree.links]

        with self.assertRaisesRegex(RuntimeError, "invalid toon alpha node graph"):
            self._repair()
        self.assertEqual([link.from_node.name for link in self.tree.links], before)

    def test_duplicate_toon_group_apply_fails_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        self.assertEqual(self._apply(), {"FINISHED"})
        duplicate = self.tree.nodes.new("ShaderNodeGroup")
        duplicate.node_tree = bpy.data.node_groups["基础三渲二"]
        before = [link.from_node.name for link in self.tree.links]

        with self.assertRaisesRegex(RuntimeError, "invalid basic toon setup"):
            self._apply()
        self.assertEqual([link.from_node.name for link in self.tree.links], before)
        self.assertEqual(len([node for node in self.tree.nodes if node.type == "GROUP"]), 2)

    def test_wrong_reserved_node_type_fails_without_mutation(self):
        self.principled.inputs["Alpha"].default_value = 0.25
        impostor = self.tree.nodes.new("ShaderNodeValue")
        impostor.name = "MMD Toon Alpha Mix"
        before = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]

        with self.assertRaisesRegex(RuntimeError, "invalid basic toon setup"):
            self._apply()
        self.assertEqual(self._node("基础三渲二"), None)
        self.assertEqual(impostor.type, "VALUE")
        after = [
            (link.from_node.name, link.from_socket.name, link.to_node.name, link.to_socket.name)
            for link in self.tree.links
        ]
        self.assertEqual(after, before)


if __name__ == "__main__":
    unittest.main(argv=[__file__])
