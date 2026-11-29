# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-3.0-or-later

from pathlib import Path
import importlib.util
import sys
import tempfile
import unittest

import bpy
import bmesh


_EXTENSION_PATH = (
    Path(__file__).resolve().parents[2] /
    "release/extensions/system/mesh_markers/__init__.py"
)
_SPEC = importlib.util.spec_from_file_location("mesh_markers_test_addon", _EXTENSION_PATH)
mesh_markers = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = mesh_markers
_SPEC.loader.exec_module(mesh_markers)


class TestMeshMarkers(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        bpy.ops.object.select_all(action='DESELECT')
        self.obj = bpy.data.objects['Cube']
        self.obj.select_set(True)
        bpy.context.view_layer.objects.active = self.obj
        self.mesh = self.obj.data
        bpy.context.window_manager.mesh_marker_name = "测试标记"

    def _attribute_state(self):
        return tuple(
            (attr.name, attr.data_type, attr.domain)
            for attr in self.mesh.attributes
        )

    @staticmethod
    def _attribute_values(attribute):
        values = [0] * len(attribute.data)
        attribute.data.foreach_get("value", values)
        return tuple(values)

    @staticmethod
    def _object_selection(mesh):
        return (
            tuple(elem.select for elem in mesh.vertices),
            tuple(elem.select for elem in mesh.edges),
            tuple(elem.select for elem in mesh.polygons),
        )

    @staticmethod
    def _bm_selection(bm):
        return (
            tuple(elem.select for elem in bm.verts),
            tuple(elem.select for elem in bm.edges),
            tuple(elem.select for elem in bm.faces),
        )

    @staticmethod
    def _layer_state(bm):
        state = []
        for domain, layers in (
            ("POINT", bm.verts.layers),
            ("EDGE", bm.edges.layers),
            ("FACE", bm.faces.layers),
            ("CORNER", bm.loops.layers),
        ):
            for layer_type in (
                "bool", "int", "float", "string", "color", "vector", "matrix",
            ):
                collection = getattr(layers, layer_type, None)
                if collection is not None:
                    state.append((
                        domain,
                        layer_type,
                        tuple(layer.name for layer in collection),
                    ))
        return tuple(state)

    @staticmethod
    def _set_object_selection(mesh, domain, indices):
        collections = {
            "POINT": mesh.vertices,
            "EDGE": mesh.edges,
            "FACE": mesh.polygons,
        }
        for collection in collections.values():
            collection.foreach_set("select", [False] * len(collection))
        collection = collections[domain]
        collection.foreach_set("select", [index in indices for index in range(len(collection))])
        bpy.context.tool_settings.mesh_select_mode = mesh_markers._TOOL_SELECT_MODE_BY_DOMAIN[domain]
        mesh.update()

    @staticmethod
    def _bm_elements(bm, element_domain):
        if element_domain == 'loops':
            return [loop for face in bm.faces for loop in face.loops]
        return getattr(bm, element_domain)

    @staticmethod
    def _set_edit_selection(bm, domain, indices):
        for collection in (bm.verts, bm.edges, bm.faces):
            for elem in collection:
                elem.select = False
        collection = mesh_markers._domain_elems(bm, domain)
        for elem in collection:
            elem.select = elem.index in indices
        bm.select_mode = mesh_markers._BM_SELECT_MODE_BY_DOMAIN[domain]
        bpy.context.tool_settings.mesh_select_mode = mesh_markers._TOOL_SELECT_MODE_BY_DOMAIN[domain]
        bm.select_flush_mode()

    @staticmethod
    def _marker_attributes(mesh, set_name):
        wanted = mesh_markers._attr_name(set_name)
        return [attr for attr in mesh.attributes if attr.name == wanted]

    @staticmethod
    def _select_all_object_domains(mesh):
        for collection in (mesh.vertices, mesh.edges, mesh.polygons):
            collection.foreach_set("select", [True] * len(collection))
        mesh.update()

    @staticmethod
    def _select_all_bmesh_domains(bm):
        for collection in (bm.verts, bm.edges, bm.faces):
            for elem in collection:
                elem.select = True

    def _assert_object_domain_selection(self, mesh, domain, indices):
        for collection_domain, collection in zip(
                mesh_markers._SUPPORTED_DOMAINS,
                (mesh.vertices, mesh.edges, mesh.polygons)):
            selected = indices if collection_domain == domain else set()
            expected = tuple(index in selected for index in range(len(collection)))
            self.assertEqual(expected, tuple(elem.select for elem in collection))

    @staticmethod
    def _expected_bm_selection(bm, domain, values):
        selected = {
            key: {index for index, value in enumerate(values) if value}
            for key in ("POINT", "EDGE", "FACE")
        }
        if domain == "POINT":
            selected["EDGE"] = {
                edge.index for edge in bm.edges
                if all(vert.index in selected["POINT"] for vert in edge.verts)
            }
            selected["FACE"] = {
                face.index for face in bm.faces
                if all(edge.index in selected["EDGE"] for edge in face.edges)
            }
        elif domain == "EDGE":
            selected["POINT"] = {
                vert.index for vert in bm.verts
                if any(edge.index in selected["EDGE"] for edge in vert.link_edges)
            }
            selected["FACE"] = {
                face.index for face in bm.faces
                if all(edge.index in selected["EDGE"] for edge in face.edges)
            }
        else:
            selected["EDGE"] = {
                edge.index for edge in bm.edges
                if any(face.index in selected["FACE"] for face in edge.link_faces)
            }
            selected["POINT"] = {
                vert.index for vert in bm.verts
                if any(face.index in selected["FACE"] for face in vert.link_faces)
            }
        return tuple(
            tuple(elem.index in selected[key] for elem in collection)
            for key, collection in (
                ("POINT", bm.verts), ("EDGE", bm.edges), ("FACE", bm.faces),
            )
        )

    def _assert_save_rejected(self, attribute_name):
        with self.assertRaisesRegex(RuntimeError, "不是布尔类型") as failure:
            bpy.ops.mesh_markers.save_set()
        self.assertIn(attribute_name, str(failure.exception))

    def _assert_cancelled_without_changes(self, before_attributes, before_values,
                                         before_selection):
        self.assertEqual(before_attributes, self._attribute_state())
        for attribute_name, values in before_values.items():
            attribute = self.mesh.attributes[attribute_name]
            self.assertEqual(values, self._attribute_values(attribute))
        self.assertEqual(before_selection, self._object_selection(self.mesh))

    def test_object_mode_non_boolean_conflicts_are_side_effect_free(self):
        cases = (
            ("point_float", "FLOAT", "POINT", "POINT"),
            ("edge_int", "INT", "EDGE", "EDGE"),
            ("face_float", "FLOAT", "FACE", "FACE"),
            ("corner_float", "FLOAT", "CORNER", "FACE"),
            ("corner_int", "INT", "CORNER", "POINT"),
        )
        for case_name, data_type, attribute_domain, selection_domain in cases:
            with self.subTest(case=case_name):
                set_name = f"冲突_{case_name}"
                attribute_name = mesh_markers._attr_name(set_name)
                attribute = self.mesh.attributes.new(attribute_name, data_type, attribute_domain)
                values = [7 + index for index in range(len(attribute.data))]
                attribute.data.foreach_set("value", values)
                self._set_object_selection(self.mesh, selection_domain, {0, 2})
                bpy.context.window_manager.mesh_marker_name = set_name

                before_attributes = self._attribute_state()
                before_values = {attribute_name: self._attribute_values(attribute)}
                before_selection = self._object_selection(self.mesh)

                self._assert_save_rejected(attribute_name)
                self._assert_cancelled_without_changes(
                    before_attributes, before_values, before_selection,
                )

    def test_edit_mode_non_boolean_conflicts_are_side_effect_free(self):
        bpy.ops.object.mode_set(mode='EDIT')
        cases = (
            ("point_float", "verts", "float", "POINT"),
            ("edge_int", "edges", "int", "EDGE"),
            ("face_float", "faces", "float", "FACE"),
            ("corner_float", "loops", "float", "FACE"),
        )
        for case_name, element_domain, layer_type, selection_domain in cases:
            with self.subTest(case=case_name):
                bm = bmesh.from_edit_mesh(self.mesh)
                bm.verts.ensure_lookup_table()
                bm.edges.ensure_lookup_table()
                bm.faces.ensure_lookup_table()
                set_name = f"编辑冲突_{case_name}"
                attribute_name = mesh_markers._attr_name(set_name)
                layers = getattr(getattr(bm, element_domain).layers, layer_type)
                layer = layers.new(attribute_name)
                value = 7 if layer_type == 'float' else 9
                for elem in self._bm_elements(bm, element_domain):
                    elem[layer] = value
                self._set_edit_selection(bm, selection_domain, {0, 2})
                bpy.context.window_manager.mesh_marker_name = set_name

                before_attributes = self._attribute_state()
                before_layers = self._layer_state(bm)
                before_values = tuple(
                    elem[layer] for elem in self._bm_elements(bm, element_domain)
                )
                before_selection = self._bm_selection(bm)

                self._assert_save_rejected(attribute_name)
                self.assertEqual(before_attributes, self._attribute_state())
                self.assertEqual(before_layers, self._layer_state(bm))
                self.assertEqual(
                    before_values,
                    tuple(elem[layer] for elem in self._bm_elements(bm, element_domain)),
                )
                self.assertEqual(before_selection, self._bm_selection(bm))
                self.assertEqual('EDIT', self.obj.mode)

    def test_boolean_marker_roundtrip_and_undo(self):
        set_name = "布尔标记"
        attribute_name = mesh_markers._attr_name(set_name)
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "POINT", {0, 2})
        bpy.ops.ed.undo_push()
        bpy.ops.ed.undo_push()
        bpy.ops.ed.undo_push()

        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        attribute = self.mesh.attributes[attribute_name]
        self.assertEqual('BOOLEAN', attribute.data_type)
        self.assertEqual('POINT', attribute.domain)
        self.assertEqual((1, 0, 1, 0, 0, 0, 0, 0), self._attribute_values(attribute))

        bpy.ops.ed.undo_push()
        bpy.ops.ed.undo()
        self.obj = bpy.data.objects['Cube']
        self.mesh = self.obj.data
        self.assertIsNone(self.mesh.attributes.get(attribute_name))
        bpy.ops.ed.redo()
        self.obj = bpy.data.objects['Cube']
        self.mesh = self.obj.data
        attribute = self.mesh.attributes[attribute_name]
        self.assertEqual((1, 0, 1, 0, 0, 0, 0, 0), self._attribute_values(attribute))

        self._set_object_selection(self.mesh, "POINT", set())
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name))
        self.assertEqual((True, False, True, False, False, False, False, False),
                         self._object_selection(self.mesh)[0])

        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name))
        self.assertIsNone(self.mesh.attributes.get(attribute_name))
        bpy.ops.ed.undo_push()
        bpy.ops.ed.undo()
        self.obj = bpy.data.objects['Cube']
        self.mesh = self.obj.data
        self.assertIsNotNone(self.mesh.attributes.get(attribute_name))
        bpy.ops.ed.redo()
        self.obj = bpy.data.objects['Cube']
        self.mesh = self.obj.data
        self.assertIsNone(self.mesh.attributes.get(attribute_name))

    def test_boolean_marker_can_be_saved_in_edit_mode(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        set_name = "编辑布尔标记"
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_edit_selection(bm, "FACE", {1, 3})

        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        attribute = self.mesh.attributes[mesh_markers._attr_name(set_name)]
        self.assertEqual('BOOLEAN', attribute.data_type)
        self.assertEqual('FACE', attribute.domain)
        layer = bm.faces.layers.bool.get(mesh_markers._attr_name(set_name))
        self.assertIsNotNone(layer)
        self.assertEqual((0, 1, 0, 1, 0, 0), tuple(bool(face[layer]) for face in bm.faces))

    def test_edit_mode_marker_name_utf8_byte_limit(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        bpy.context.window_manager.mesh_marker_name = "界" * 20
        self._set_edit_selection(bm, "FACE", {1, 3})
        before_attributes = self._attribute_state()
        before_layers = self._layer_state(bm)
        before_selection = self._bm_selection(bm)
        with self.assertRaisesRegex(RuntimeError, "64 UTF-8 字节上限"):
            bpy.ops.mesh_markers.save_set()
        self.assertEqual(before_attributes, self._attribute_state())
        self.assertEqual(before_layers, self._layer_state(bm))
        self.assertEqual(before_selection, self._bm_selection(bm))
        self.assertEqual('EDIT', self.obj.mode)

        boundary_name = "界" * 19
        attribute_name = mesh_markers._attr_name(boundary_name)
        self.assertEqual(64, len(attribute_name.encode("utf-8")))
        bpy.context.window_manager.mesh_marker_name = boundary_name
        self._set_edit_selection(bm, "POINT", {0, 2})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        layer = mesh_markers._boolean_layer(bm, "POINT", attribute_name, False)
        self.assertIsNotNone(layer)
        self.assertEqual(64, len(layer.name.encode("utf-8")))
        bpy.ops.object.mode_set(mode='OBJECT')
        attribute = self.mesh.attributes[attribute_name]
        self.assertEqual(64, len(attribute.name.encode("utf-8")))
        self.assertEqual((1, 0, 1, 0, 0, 0, 0, 0), self._attribute_values(attribute))

    def test_object_mode_marker_domains_roundtrip(self):
        cases = (
            ("POINT", {0, 2}),
            ("EDGE", {0, 2}),
            ("FACE", {1, 3}),
        )
        for domain, indices in cases:
            with self.subTest(domain=domain):
                set_name = f"物体_{domain}"
                attribute_name = mesh_markers._attr_name(set_name)
                bpy.context.window_manager.mesh_marker_name = set_name
                self._set_object_selection(self.mesh, domain, indices)

                self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
                attributes = self._marker_attributes(self.mesh, set_name)
                self.assertEqual(1, len(attributes))
                attribute = attributes[0]
                self.assertEqual('BOOLEAN', attribute.data_type)
                self.assertEqual(domain, attribute.domain)
                elems = mesh_markers._domain_elems(self.mesh, domain)
                expected_values = tuple(
                    int(index in indices) for index in range(len(elems))
                )
                self.assertEqual(expected_values, self._attribute_values(attribute))

                self._select_all_object_domains(self.mesh)
                bpy.context.tool_settings.mesh_select_mode = (True, False, False)
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
                )
                self._assert_object_domain_selection(self.mesh, domain, indices)
                self.assertEqual(
                    (True, False, False),
                    tuple(bpy.context.tool_settings.mesh_select_mode),
                )

                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
                )
                self.assertIsNone(self.mesh.attributes.get(attribute_name))

    def test_object_mode_marker_name_utf8_byte_limit(self):
        overlong_name = "界" * 20
        bpy.context.window_manager.mesh_marker_name = overlong_name
        self._set_object_selection(self.mesh, "POINT", {0, 2})
        before_attributes = self._attribute_state()
        before_selection = self._object_selection(self.mesh)
        with self.assertRaisesRegex(RuntimeError, "64 UTF-8 字节上限"):
            bpy.ops.mesh_markers.save_set()
        self._assert_cancelled_without_changes(
            before_attributes, {}, before_selection,
        )

        boundary_name = "界" * 19
        attribute_name = mesh_markers._attr_name(boundary_name)
        self.assertEqual(64, len(attribute_name.encode("utf-8")))
        bpy.context.window_manager.mesh_marker_name = boundary_name
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        attribute = self.mesh.attributes[attribute_name]
        self.assertEqual(64, len(attribute.name.encode("utf-8")))
        self.assertEqual((1, 0, 1, 0, 0, 0, 0, 0), self._attribute_values(attribute))

    def test_object_recall_preserves_select_mode(self):
        set_name = "对象召回模式"
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "FACE", {1, 3})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())

        bpy.context.tool_settings.mesh_select_mode = (True, False, False)
        for collection in (self.mesh.vertices, self.mesh.edges, self.mesh.polygons):
            collection.foreach_set("select", [False] * len(collection))
        self.mesh.update()
        self._assert_object_domain_selection(self.mesh, "FACE", set())
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name))
        self._assert_object_domain_selection(self.mesh, "FACE", {1, 3})
        self.assertEqual((True, False, False), tuple(bpy.context.tool_settings.mesh_select_mode))

    def test_external_object_marker_preserves_surrounding_whitespace(self):
        set_name = " Foo "
        attribute_name = mesh_markers._attr_name(set_name)
        attribute = self.mesh.attributes.new(attribute_name, 'BOOLEAN', 'POINT')
        values = (1, 0, 1, 0, 0, 0, 0, 0)
        attribute.data.foreach_set("value", values)
        self.assertEqual([(set_name, 'POINT')], mesh_markers._existing_sets(self.mesh))

        self._set_object_selection(self.mesh, "POINT", set())
        self.assertEqual(
            {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
        )
        self._assert_object_domain_selection(self.mesh, "POINT", {0, 2})
        self.assertEqual(
            {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
        )
        self.assertIsNone(self.mesh.attributes.get(attribute_name))

    def test_edit_mode_marker_domains_roundtrip(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        cases = (
            ("POINT", {0, 2}),
            ("EDGE", {0, 2}),
            ("FACE", {1, 3}),
        )
        for domain, indices in cases:
            with self.subTest(domain=domain):
                set_name = f"编辑_{domain}"
                attribute_name = mesh_markers._attr_name(set_name)
                bpy.context.window_manager.mesh_marker_name = set_name
                self._set_edit_selection(bm, domain, indices)

                self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
                attributes = self._marker_attributes(self.mesh, set_name)
                self.assertEqual(1, len(attributes))
                self.assertEqual('BOOLEAN', attributes[0].data_type)
                self.assertEqual(domain, attributes[0].domain)
                layer = mesh_markers._boolean_layer(bm, domain, attribute_name, False)
                self.assertIsNotNone(layer)
                values = tuple(
                    bool(elem[layer])
                    for elem in mesh_markers._domain_elems(bm, domain)
                )
                self.assertEqual(
                    tuple(index in indices for index in range(len(values))), values,
                )
                expected_selection = self._expected_bm_selection(bm, domain, values)

                self._select_all_bmesh_domains(bm)
                bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
                )
                self.assertEqual(expected_selection, self._bm_selection(bm))
                self.assertEqual(
                    mesh_markers._BM_SELECT_MODE_BY_DOMAIN[domain], bm.select_mode,
                )
                self.assertEqual(
                    mesh_markers._TOOL_SELECT_MODE_BY_DOMAIN[domain],
                    tuple(bpy.context.tool_settings.mesh_select_mode),
                )

                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
                )
                self.assertIsNone(
                    mesh_markers._boolean_layer(bm, domain, attribute_name, False),
                )
                self.assertIsNone(self.mesh.attributes.get(attribute_name))

    def test_external_edit_marker_preserves_surrounding_whitespace(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        set_name = " Foo "
        attribute_name = mesh_markers._attr_name(set_name)
        layer = bm.verts.layers.bool.new(attribute_name)
        values = (1, 0, 1, 0, 0, 0, 0, 0)
        for vert, value in zip(bm.verts, values):
            vert[layer] = bool(value)
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
        self.assertEqual([(set_name, 'POINT')], mesh_markers._existing_sets(self.mesh))

        self._select_all_bmesh_domains(bm)
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
        self.assertEqual(
            {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
        )
        self.assertEqual(
            self._expected_bm_selection(bm, "POINT", values), self._bm_selection(bm),
        )
        self.assertEqual(
            {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
        )
        self.assertIsNone(
            mesh_markers._boolean_layer(bm, "POINT", attribute_name, False),
        )
        self.assertIsNone(self.mesh.attributes.get(attribute_name))

    def test_object_mode_combined_select_mode_is_rejected_without_changes(self):
        self._set_object_selection(self.mesh, "POINT", {0, 2})
        for select_mode in (
                (True, False, True), (True, True, True), (False, False, False)):
            with self.subTest(select_mode=select_mode):
                bpy.context.tool_settings.mesh_select_mode = select_mode
                before_attributes = self._attribute_state()
                before_selection = self._object_selection(self.mesh)
                with self.assertRaisesRegex(RuntimeError, "一种选择模式"):
                    bpy.ops.mesh_markers.save_set()
                self._assert_cancelled_without_changes(
                    before_attributes, {}, before_selection,
                )

    def test_edit_mode_combined_select_mode_is_rejected_without_changes(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        self._set_edit_selection(bm, "FACE", {1, 3})
        for select_mode in (
                (True, False, True), (True, True, True), (False, False, False)):
            with self.subTest(select_mode=select_mode):
                bpy.context.tool_settings.mesh_select_mode = select_mode
                before_attributes = self._attribute_state()
                before_layers = self._layer_state(bm)
                before_selection = self._bm_selection(bm)
                with self.assertRaisesRegex(RuntimeError, "一种选择模式"):
                    bpy.ops.mesh_markers.save_set()
                self.assertEqual(before_attributes, self._attribute_state())
                self.assertEqual(before_layers, self._layer_state(bm))
                self.assertEqual(before_selection, self._bm_selection(bm))
                self.assertEqual('EDIT', self.obj.mode)

    def test_empty_selection_uses_single_mode_in_object_mode(self):
        for domain in mesh_markers._SUPPORTED_DOMAINS:
            with self.subTest(domain=domain):
                set_name = f"物体空_{domain}"
                attribute_name = mesh_markers._attr_name(set_name)
                bpy.context.window_manager.mesh_marker_name = set_name
                self._set_object_selection(self.mesh, domain, set())

                self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
                attribute = self.mesh.attributes[attribute_name]
                self.assertEqual(domain, attribute.domain)
                self.assertEqual(
                    (0,) * len(attribute.data), self._attribute_values(attribute),
                )

                self._select_all_object_domains(self.mesh)
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
                )
                self.assertEqual(
                    (False,) * len(self.mesh.vertices),
                    self._object_selection(self.mesh)[0],
                )
                self.assertEqual(
                    (False,) * len(self.mesh.edges),
                    self._object_selection(self.mesh)[1],
                )
                self.assertEqual(
                    (False,) * len(self.mesh.polygons),
                    self._object_selection(self.mesh)[2],
                )
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
                )

    def test_empty_selection_uses_single_mode_in_edit_mode(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        for domain in mesh_markers._SUPPORTED_DOMAINS:
            with self.subTest(domain=domain):
                set_name = f"编辑空_{domain}"
                attribute_name = mesh_markers._attr_name(set_name)
                bpy.context.window_manager.mesh_marker_name = set_name
                self._set_edit_selection(bm, domain, set())

                self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
                attribute = self.mesh.attributes[attribute_name]
                self.assertEqual(domain, attribute.domain)
                layer = mesh_markers._boolean_layer(bm, domain, attribute_name, False)
                self.assertIsNotNone(layer)
                self.assertFalse(any(
                    elem[layer] for elem in mesh_markers._domain_elems(bm, domain)
                ))

                self._select_all_bmesh_domains(bm)
                bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name),
                )
                self.assertEqual(
                    tuple((False,) * len(collection) for collection in (
                        bm.verts, bm.edges, bm.faces,
                    )),
                    self._bm_selection(bm),
                )
                self.assertEqual(
                    {'FINISHED'}, bpy.ops.mesh_markers.delete_set(name=set_name),
                )

    def test_object_mode_save_uses_mode_instead_of_selection_guess(self):
        set_name = "物体模式优先"
        attribute_name = mesh_markers._attr_name(set_name)
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "FACE", {1, 3})
        bpy.context.tool_settings.mesh_select_mode = (True, False, False)

        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        attribute = self.mesh.attributes[attribute_name]
        self.assertEqual('POINT', attribute.domain)
        self.assertEqual((0,) * len(self.mesh.vertices), self._attribute_values(attribute))

    def test_cross_domain_overwrite_leaves_one_object_marker(self):
        set_name = "跨域覆盖"
        attribute_name = mesh_markers._attr_name(set_name)
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "POINT", {0, 2})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        self._set_object_selection(self.mesh, "FACE", {1, 3})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())

        attributes = self._marker_attributes(self.mesh, set_name)
        self.assertEqual(1, len(attributes))
        self.assertEqual('FACE', attributes[0].domain)
        self.assertEqual((0, 1, 0, 1, 0, 0), self._attribute_values(attributes[0]))
        self.assertEqual([(set_name, 'FACE')], mesh_markers._existing_sets(self.mesh))

        self._select_all_object_domains(self.mesh)
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name))
        self._assert_object_domain_selection(self.mesh, "FACE", {1, 3})

    def test_save_repairs_legacy_duplicate_bmesh_markers(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        set_name = "历史重复"
        attribute_name = mesh_markers._attr_name(set_name)
        point_layer = bm.verts.layers.bool.new(attribute_name)
        face_layer = bm.faces.layers.bool.new(attribute_name)
        for elem in bm.verts:
            elem[point_layer] = elem.index in {0, 2}
        for elem in bm.faces:
            elem[face_layer] = elem.index in {1, 3}
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
        self.assertEqual(2, len(self._marker_attributes(self.mesh, set_name)))

        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_edit_selection(bm, "FACE", {1, 3})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())

        attributes = self._marker_attributes(self.mesh, set_name)
        self.assertEqual(1, len(attributes))
        self.assertEqual('FACE', attributes[0].domain)
        self.assertIsNone(bm.verts.layers.bool.get(attribute_name))
        self.assertIsNotNone(bm.faces.layers.bool.get(attribute_name))
        self.assertEqual(
            [(set_name, 'FACE')], mesh_markers._existing_sets(self.mesh),
        )

    def test_historical_duplicate_markers_are_rejected_without_changes(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        set_name = "歧义重复"
        attribute_name = mesh_markers._attr_name(set_name)
        point_layer = bm.verts.layers.bool.new(attribute_name)
        face_layer = bm.faces.layers.bool.new(attribute_name)
        for elem in bm.verts:
            elem[point_layer] = elem.index in {0, 2}
        for elem in bm.faces:
            elem[face_layer] = elem.index in {1, 3}
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
        self._select_all_bmesh_domains(bm)
        before_attributes = self._attribute_state()
        before_layers = self._layer_state(bm)
        before_values = (
            tuple(elem[point_layer] for elem in bm.verts),
            tuple(elem[face_layer] for elem in bm.faces),
        )
        before_selection = self._bm_selection(bm)

        with self.assertRaisesRegex(RuntimeError, "多个域"):
            bpy.ops.mesh_markers.recall_set(name=set_name)
        self.assertEqual(before_attributes, self._attribute_state())
        self.assertEqual(before_layers, self._layer_state(bm))
        self.assertEqual(before_values, (
            tuple(elem[point_layer] for elem in bm.verts),
            tuple(elem[face_layer] for elem in bm.faces),
        ))
        self.assertEqual(before_selection, self._bm_selection(bm))

        with self.assertRaisesRegex(RuntimeError, "多个域"):
            bpy.ops.mesh_markers.delete_set(name=set_name)
        self.assertEqual(before_attributes, self._attribute_state())
        self.assertEqual(before_layers, self._layer_state(bm))
        self.assertEqual(before_selection, self._bm_selection(bm))

    def test_corner_boolean_markers_are_ignored(self):
        set_name = "角点布尔"
        attribute_name = mesh_markers._attr_name(set_name)
        attribute = self.mesh.attributes.new(attribute_name, 'BOOLEAN', 'CORNER')
        attribute.data.foreach_set("value", [1] * len(attribute.data))
        self.assertEqual([], mesh_markers._existing_sets(self.mesh))

        with self.assertRaisesRegex(RuntimeError, "不存在"):
            bpy.ops.mesh_markers.recall_set(name=set_name)
        with self.assertRaisesRegex(RuntimeError, "不存在"):
            bpy.ops.mesh_markers.delete_set(name=set_name)
        self.assertEqual('CORNER', self.mesh.attributes[attribute_name].domain)
        self.assertEqual(
            (1,) * len(attribute.data), self._attribute_values(attribute),
        )

        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "FACE", {1, 3})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        attributes = self._marker_attributes(self.mesh, set_name)
        self.assertEqual(1, len(attributes))
        self.assertEqual('FACE', attributes[0].domain)

    def test_corner_boolean_layers_are_ignored_in_edit_mode(self):
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(self.mesh)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        set_name = "编辑角点布尔"
        attribute_name = mesh_markers._attr_name(set_name)
        corner_layer = bm.loops.layers.bool.new(attribute_name)
        for loop in self._bm_elements(bm, 'loops'):
            loop[corner_layer] = True
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)
        self.assertEqual([], mesh_markers._existing_sets(self.mesh))

        with self.assertRaisesRegex(RuntimeError, "不存在"):
            bpy.ops.mesh_markers.recall_set(name=set_name)
        with self.assertRaisesRegex(RuntimeError, "不存在"):
            bpy.ops.mesh_markers.delete_set(name=set_name)
        self.assertIsNotNone(bm.loops.layers.bool.get(attribute_name))

        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_edit_selection(bm, "FACE", {1, 3})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())
        self.assertIsNone(bm.loops.layers.bool.get(attribute_name))
        attributes = self._marker_attributes(self.mesh, set_name)
        self.assertEqual(1, len(attributes))
        self.assertEqual('FACE', attributes[0].domain)

    def test_marker_survives_save_and_reopen(self):
        set_name = "持久化"
        bpy.context.window_manager.mesh_marker_name = set_name
        self._set_object_selection(self.mesh, "EDGE", {0, 2})
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.save_set())

        with tempfile.TemporaryDirectory() as directory:
            filepath = Path(directory) / "mesh_markers.blend"
            bpy.ops.wm.save_as_mainfile(filepath=str(filepath))
            bpy.ops.wm.open_mainfile(filepath=str(filepath))

        self.obj = bpy.data.objects['Cube']
        self.mesh = self.obj.data
        bpy.context.view_layer.objects.active = self.obj
        self.obj.select_set(True)
        self._select_all_object_domains(self.mesh)
        self.assertEqual({'FINISHED'}, bpy.ops.mesh_markers.recall_set(name=set_name))
        self._assert_object_domain_selection(self.mesh, "EDGE", {0, 2})


if __name__ == '__main__':
    mesh_markers.register()
    try:
        unittest.main(argv=[__file__])
    finally:
        mesh_markers.unregister()
