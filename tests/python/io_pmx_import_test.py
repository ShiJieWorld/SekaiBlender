# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import math
from pathlib import Path
import struct
import tempfile
import unittest

import bpy


def _text(value, encoding):
    data = value.encode(encoding)
    return struct.pack("<i", len(data)) + data


def _rigid_body_bytes(name_local, name_universal, mass, position_y, *, encoding,
                      bone_index_size, bone_index=-1, shape_type=0,
                      shape_size=(1.0, 1.0, 1.0)):
    bone_index_format = {1: "b", 2: "h", 4: "i"}[bone_index_size]
    return (
        _text(name_local, encoding) + _text(name_universal, encoding) +
        struct.pack("<" + bone_index_format + "BHB", bone_index, 0, 0, shape_type) +
        struct.pack("<9f", *shape_size, 0.0, position_y, 0.0, 0.0, 0.0, 0.0) +
        struct.pack("<5fB", mass, 0.0, 0.0, 0.0, 0.0, 1)
    )


def pmx_with_rigid_body(mass, *, name_local="", name_universal="", position_y=0.0,
                        encoding="utf-8", bone_index_size=1, preceding_body=False):
    header = struct.pack("<4sf9B", b"PMX ", 2.0, 8, int(encoding == "utf-8"), 0,
                         1, 1, 1, bone_index_size, 1, 1)
    empty_model_strings = bytes(4 * 4)
    empty_section_counts = bytes(7 * 4)
    bodies = [_rigid_body_bytes(
        name_local, name_universal, mass, position_y,
        encoding=encoding, bone_index_size=bone_index_size,
    )]
    if preceding_body:
        bodies.insert(0, _rigid_body_bytes(
            "First", "", 1.0, 0.0, encoding=encoding, bone_index_size=bone_index_size,
        ))
    rigid_bodies = struct.pack("<i", len(bodies)) + b"".join(bodies)
    empty_joint_count = bytes(4)
    return header + empty_model_strings + empty_section_counts + rigid_bodies + empty_joint_count


def minimal_pmx_with_non_finite_unused_shape_sizes(*, face_vertex_count=3,
                                                    face_indices=b"\x00\x01\x02",
                                                    morph_section=b"\x00\x00\x00\x00",
                                                    version=2.0,
                                                    vertex_positions=((0.0, 0.0, 0.0),
                                                                      (1.0, 0.0, 0.0),
                                                                      (0.0, 1.0, 0.0)),
                                                    morph_index_size=1,
                                                    material_face_counts=None):
    header = struct.pack("<4sf9B", b"PMX ", version, 8, 1, 0, 1, 1, 1, 1,
                         morph_index_size, 1)
    model_info = _text("BoundaryModel", "utf-8") + _text("", "utf-8") * 3
    vertices = []
    for position in vertex_positions:
        vertices.append(
            struct.pack("<8fB", *position, 0.0, 0.0, 0.0, 0.0, 0.0, 0) +
            struct.pack("<b", 0) + struct.pack("<f", 1.0)
        )
    vertex_section = struct.pack("<i", len(vertices)) + b"".join(vertices)
    face_section = struct.pack("<i", len(face_indices)) + face_indices
    texture_section = struct.pack("<i", 0)
    materials = []
    for material_index, count in enumerate(material_face_counts or (face_vertex_count,)):
        material_name = "Mat" if material_face_counts is None else f"Mat{material_index}"
        materials.append(
            _text(material_name, "utf-8") + _text("", "utf-8") +
            struct.pack("<4f", 1.0, 1.0, 1.0, 1.0) +
            struct.pack("<3f", 0.0, 0.0, 0.0) + struct.pack("<f", 0.0) +
            struct.pack("<3f", 0.0, 0.0, 0.0) + struct.pack("<B", 0) +
            struct.pack("<4f", 0.0, 0.0, 0.0, 1.0) + struct.pack("<f", 0.0) +
            struct.pack("<b", -1) + struct.pack("<b", -1) + struct.pack("<B", 0) +
            struct.pack("<B", 0) + struct.pack("<B", 0) + _text("", "utf-8") +
            struct.pack("<i", count)
        )
    material_section = struct.pack("<i", len(materials)) + b"".join(materials)
    bone = (
        _text("Root", "utf-8") + _text("", "utf-8") +
        struct.pack("<3f", 0.0, 0.0, 0.0) + struct.pack("<b", -1) +
        struct.pack("<i", 0) + struct.pack("<H", 0) + struct.pack("<3f", 0.0, 0.0, 1.0)
    )
    bone_section = struct.pack("<i", 1) + bone
    display_section = struct.pack("<i", 0)
    rigid_section = struct.pack("<i", 2) + b"".join((
        _rigid_body_bytes(
            "Sphere", "", 1.0, 0.0, encoding="utf-8", bone_index_size=1,
            bone_index=0, shape_type=0, shape_size=(1.0, float("nan"), float("inf")),
        ),
        _rigid_body_bytes(
            "Capsule", "", 1.0, 0.0, encoding="utf-8", bone_index_size=1,
            bone_index=0, shape_type=2, shape_size=(1.0, 2.0, float("nan")),
        ),
    ))
    joint_section = struct.pack("<i", 0)
    return b"".join((
        header, model_info, vertex_section, face_section, texture_section,
        material_section, bone_section, morph_section, display_section,
        rigid_section, joint_section,
    ))


def vertex_morph_section(offset_y, repeat=1):
    offset = struct.pack("<b3f", 0, 0.0, offset_y, 0.0)
    return b"".join((
        struct.pack("<i", 1),
        _text("Vertex Morph", "utf-8"),
        _text("", "utf-8"),
        bytes((0, 1)),
        struct.pack("<i", repeat),
        offset * repeat,
    ))


def cyclic_group_morph_section():
    def group_morph(name, target):
        return b"".join((
            _text(name, "utf-8"),
            _text("", "utf-8"),
            bytes((0, 0)),
            struct.pack("<i", 1),
            struct.pack("<bf", target, 1.0),
        ))

    return struct.pack("<i", 2) + group_morph("Group A", 1) + group_morph("Group B", 0)


def protective_group_morph_section(influence=2000000.0):
    return b"".join((
        struct.pack("<i", 2),
        _text("Vertex Morph", "utf-8"),
        _text("", "utf-8"),
        bytes((0, 1)),
        struct.pack("<i", 1),
        struct.pack("<b3f", 0, 1001.0, 0.0, 0.0),
        _text("Protective Group", "utf-8"),
        _text("", "utf-8"),
        bytes((0, 0)),
        struct.pack("<i", 1),
        struct.pack("<bf", 0, influence),
    ))


def deep_cyclic_group_morph_section(length=257):
    def group_morph(name, target):
        return b"".join((
            _text(name, "utf-8"),
            _text("", "utf-8"),
            bytes((0, 0)),
            struct.pack("<i", 1),
            struct.pack("<if", target, 1.0),
        ))

    return struct.pack("<i", length) + b"".join(
        group_morph(f"Group {index}", (index + 1) % length)
        for index in range(length)
    )


def many_group_morph_section(group_count=60):
    vertex = b"".join((
        _text("Vertex Morph", "utf-8"),
        _text("", "utf-8"),
        bytes((0, 1)),
        struct.pack("<i", 1),
        struct.pack("<b3f", 0, 1001.0, 0.0, 0.0),
    ))
    groups = b"".join(
        b"".join((
            _text(f"Group {index}", "utf-8"),
            _text("", "utf-8"),
            bytes((0, 0)),
            struct.pack("<i", 1),
            struct.pack("<bf", 0, 1.0),
        ))
        for index in range(group_count)
    )
    return struct.pack("<i", group_count + 1) + vertex + groups


class TestPMXImport(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.initial_data = self._data_snapshot()

    @staticmethod
    def _data_snapshot():
        snapshot = {}
        for prop in bpy.data.bl_rna.properties:
            if prop.type != 'COLLECTION':
                continue
            collection = getattr(bpy.data, prop.identifier, None)
            if collection is not None and hasattr(collection, 'keys'):
                snapshot[prop.identifier] = set(collection.keys())
        return snapshot

    @staticmethod
    def _warnings(start=0):
        return [
            report.message
            for report in tuple(bpy.context.window_manager.reports)[start:]
            if report.type == "WARNING"
        ]

    @staticmethod
    def _physics_definition():
        for collection in bpy.data.collections:
            properties = collection.bl_system_properties_get() or {}
            if "mmd_physics_definition" in properties:
                return properties["mmd_physics_definition"]
        raise AssertionError("No PMX physics definition found")

    def _assert_finite_shape_sizes(self):
        sizes = [list(body["shape_size"]) for body in self._physics_definition()["rigid_bodies"]]
        self.assertEqual(len(sizes), 2)
        for size in sizes:
            self.assertTrue(all(math.isfinite(value) for value in size))
        expected = ((0.08, 0.0, 0.0), (0.08, 0.16, 0.0))
        for actual, wanted in zip(sizes, expected):
            for value, target in zip(actual, wanted):
                self.assertAlmostEqual(value, target, places=6)

    @staticmethod
    def _select_imported_mesh():
        mesh = next(
            obj for obj in bpy.data.objects
            if obj.type == "MESH" and "pmx_vertex_index" in obj.data.attributes
        )
        bpy.ops.object.select_all(action="DESELECT")
        mesh.select_set(True)
        bpy.context.view_layer.objects.active = mesh

    @staticmethod
    def _selection_snapshot():
        active = bpy.context.view_layer.objects.active
        return (
            active.name if active is not None else None,
            tuple(sorted(
                obj.name for obj in bpy.context.view_layer.objects
                if obj.select_get()
            )),
        )

    def test_missing_file_reports_error(self):
        filepath = self.directory / "missing.pmx"
        with self.assertRaisesRegex(RuntimeError, r"File not found: .*missing\.pmx"):
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)

    def test_invalid_material_face_range_fails_without_scene_changes(self):
        filepath = self.directory / "invalid_face_range.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            face_vertex_count=6,
        ))
        with self.assertRaisesRegex(RuntimeError, "material face ranges exceed"):
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)

    def test_invalid_face_index_count_fails_without_scene_or_selection_changes(self):
        cube = bpy.data.objects["Cube"]
        camera = bpy.data.objects["Camera"]
        bpy.ops.object.select_all(action="DESELECT")
        cube.select_set(True)
        camera.select_set(True)
        bpy.context.view_layer.objects.active = cube
        before_selection = self._selection_snapshot()
        filepath = self.directory / "invalid_face_indices.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            face_indices=b"\x00\x01\x02\x00",
        ))

        with self.assertRaisesRegex(RuntimeError, "face index count is not a multiple of 3"):
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)
        self.assertEqual(self._selection_snapshot(), before_selection)

    def test_late_group_morph_failure_reports_error_and_restores_state(self):
        cube = bpy.data.objects["Cube"]
        camera = bpy.data.objects["Camera"]
        bpy.ops.object.select_all(action="DESELECT")
        cube.select_set(True)
        camera.select_set(True)
        bpy.context.view_layer.objects.active = cube
        before_selection = self._selection_snapshot()
        filepath = self.directory / "cyclic_group_morph.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            morph_section=cyclic_group_morph_section(),
        ))

        with self.assertRaises(RuntimeError) as failure:
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        message = str(failure.exception)
        self.assertTrue(message.startswith("Error: PMX import failed"))
        self.assertIn("PMX group morph graph is invalid", message)
        self.assertEqual(self._data_snapshot(), self.initial_data)
        self.assertEqual(self._selection_snapshot(), before_selection)

    def test_deep_group_morph_cycle_is_not_hidden_by_depth_limit(self):
        filepath = self.directory / "deep_cycle.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            morph_section=deep_cyclic_group_morph_section(),
            morph_index_size=4,
        ))
        with self.assertRaisesRegex(RuntimeError, "PMX group morph graph is invalid"):
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)

    def test_driver_expression_budget_truncates_instead_of_failing_batch(self):
        for split_by_material in (False, True):
            with self.subTest(split_by_material=split_by_material):
                bpy.ops.wm.read_homefile(use_factory_startup=True)
                filepath = self.directory / f"many_groups_{split_by_material}.pmx"
                filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
                    morph_section=many_group_morph_section(),
                    face_indices=b"\x00\x01\x02\x00\x02\x03",
                    vertex_positions=((0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                                      (0.0, 1.0, 0.0), (1.0, 1.0, 0.0)),
                    material_face_counts=(3, 3),
                ))
                report_start = len(tuple(bpy.context.window_manager.reports))
                self.assertEqual(
                    bpy.ops.wm.pmx_import(
                        filepath=str(filepath),
                        split_by_material=split_by_material,
                    ),
                    {'FINISHED'},
                )
                truncation_warnings = [
                    message for message in self._warnings(report_start)
                    if "Driver expression truncated" in message
                ]
                self.assertEqual(1, len(truncation_warnings))
                summaries = [
                    report.message
                    for report in tuple(bpy.context.window_manager.reports)[report_start:]
                    if report.message.startswith("PMX Group Morph channels:")
                ]
                self.assertEqual(1, len(summaries))
                self.assertIn("1 warnings", summaries[0])
                controller = bpy.data.objects.get("PMXMorphController")
                self.assertIsNotNone(controller)
                self.assertIn("Group 59", controller.data.shape_keys.key_blocks)
                mesh = next(
                    obj.data for obj in bpy.data.objects
                    if obj.type == "MESH" and obj.data.shape_keys is not None
                    and "Vertex Morph" in obj.data.shape_keys.key_blocks
                )
                driver = next(
                    fcurve.driver for fcurve in mesh.shape_keys.animation_data.drivers
                    if "Vertex Morph" in fcurve.data_path
                )
                self.assertLessEqual(len(driver.expression), 255)
                self.assertLess(len(driver.variables), 61)
                definition = next(
                    properties["mmd_pmx_morph_definition"]
                    for collection in bpy.data.collections
                    if "mmd_pmx_morph_definition" in
                    (collection.bl_system_properties_get() or {})
                    for properties in [collection.bl_system_properties_get()]
                )
                self.assertTrue(definition["valid"])
                self.assertEqual(1, definition["warning_count"])
                blend_path = self.directory / f"driver_budget_{split_by_material}.blend"
                bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
                bpy.ops.wm.open_mainfile(filepath=str(blend_path))
                reopened_definition = next(
                    properties["mmd_pmx_morph_definition"]
                    for collection in bpy.data.collections
                    if "mmd_pmx_morph_definition" in
                    (collection.bl_system_properties_get() or {})
                    for properties in [collection.bl_system_properties_get()]
                )
                self.assertEqual(1, reopened_definition["warning_count"])

    def test_expansion_warnings_are_merged_into_persisted_definition(self):
        filepath = self.directory / "expansion_warning.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            morph_section=protective_group_morph_section(2000000000.0),
        ))
        report_start = len(tuple(bpy.context.window_manager.reports))
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
        self.assertTrue(any(
            "expansion coefficient" in message
            for message in self._warnings(report_start)
        ))
        definition = next(
            properties["mmd_pmx_morph_definition"]
            for collection in bpy.data.collections
            if "mmd_pmx_morph_definition" in
            (collection.bl_system_properties_get() or {})
            for properties in [collection.bl_system_properties_get()]
        )
        self.assertTrue(definition["valid"])
        self.assertGreaterEqual(definition["warning_count"], 2)

    def test_large_finite_vertex_morph_offset_imports(self):
        for version in (2.0, 2.1):
            with self.subTest(version=version):
                bpy.ops.wm.read_homefile(use_factory_startup=True)
                filepath = self.directory / f"large_finite_morph_{version}.pmx"
                filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
                    morph_section=vertex_morph_section(1001.0),
                    version=version,
                ))
                self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
                mesh = next(
                    obj.data for obj in bpy.data.objects
                    if obj.type == "MESH" and obj.data.shape_keys is not None
                )
                key_block = mesh.shape_keys.key_blocks["Vertex Morph"]
                self.assertAlmostEqual(key_block.data[0].co.z, 80.08, places=4)

    def test_vertex_morph_offset_adds_to_nonzero_base(self):
        filepath = self.directory / "nonzero_base_morph.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            morph_section=vertex_morph_section(1001.0),
            vertex_positions=((0.0, 0.25, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ))
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
        mesh = next(
            obj.data for obj in bpy.data.objects
            if obj.type == "MESH" and obj.data.shape_keys is not None
        )
        key_block = mesh.shape_keys.key_blocks["Vertex Morph"]
        self.assertAlmostEqual(key_block.data[0].co.z, 80.10, places=4)

    def test_non_finite_vertex_morph_offsets_fail_before_scene_changes(self):
        for value in (float("nan"), float("inf")):
            with self.subTest(value=value):
                filepath = self.directory / f"non_finite_morph_{value}.pmx"
                filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
                    morph_section=vertex_morph_section(value),
                ))
                with self.assertRaisesRegex(RuntimeError, "Non-finite floating-point value"):
                    bpy.ops.wm.pmx_import(filepath=str(filepath))
                self.assertEqual(self._data_snapshot(), self.initial_data)

    def test_accumulated_vertex_morph_overflow_fails_before_scene_changes(self):
        filepath = self.directory / "overflowing_morph.pmx"
        filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
            morph_section=vertex_morph_section(3.0e38, repeat=15),
        ))
        with self.assertRaisesRegex(RuntimeError, "accumulated offset overflows"):
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)

    def test_group_morph_protective_limit_warns_and_imports(self):
        for split_by_material in (False, True):
            with self.subTest(split_by_material=split_by_material):
                bpy.ops.wm.read_homefile(use_factory_startup=True)
                filepath = self.directory / f"protective_group_morph_{split_by_material}.pmx"
                filepath.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes(
                    morph_section=protective_group_morph_section(),
                ))
                report_start = len(tuple(bpy.context.window_manager.reports))
                self.assertEqual(
                    bpy.ops.wm.pmx_import(
                        filepath=str(filepath),
                        split_by_material=split_by_material,
                    ),
                    {'FINISHED'},
                )
                self.assertTrue(any(
                    "Group Morph influence exceeds the configured limit" in message
                    for message in self._warnings(report_start)
                ))
                controller = bpy.data.objects.get("PMXMorphController")
                self.assertIsNotNone(controller)
                self.assertIn("Protective Group", controller.data.shape_keys.key_blocks)
                mesh = next(
                    obj.data for obj in bpy.data.objects
                    if obj.type == "MESH" and obj.data.shape_keys is not None
                    and "Vertex Morph" in obj.data.shape_keys.key_blocks
                )
                drivers = mesh.shape_keys.animation_data.drivers
                self.assertTrue(any(
                    "Vertex Morph" in fcurve.data_path and
                    "2000000" in fcurve.driver.expression
                    for fcurve in drivers
                ))
                definition = next(
                    properties["mmd_pmx_morph_definition"]
                    for collection in bpy.data.collections
                    if "mmd_pmx_morph_definition" in
                    (collection.bl_system_properties_get() or {})
                    for properties in [collection.bl_system_properties_get()]
                )
                self.assertTrue(definition["valid"])
                self.assertGreaterEqual(definition["warning_count"], 1)
                self.assertTrue(any(
                    channel["pmx_name_local"] == "Protective Group"
                    for channel in definition["channels"]
                ))

    def rigid_body_parse_error(self, data):
        filepath = self.directory / "invalid.pmx"
        filepath.write_bytes(data)
        with self.assertRaises(RuntimeError) as failure:
            bpy.ops.wm.pmx_import(filepath=str(filepath))
        self.assertEqual(self._data_snapshot(), self.initial_data)
        message = str(failure.exception)
        self.assertIn(
            "Failed to parse PMX 'invalid.pmx': PMX parse failed in rigid bodies", message
        )
        self.assertIn(f"file size {len(data)}", message)
        return message

    def test_non_finite_rigid_body_mass_imports_with_warning(self):
        mass = float("nan")
        data = pmx_with_rigid_body(mass, name_local="前髪\n右", preceding_body=True)
        filepath = self.directory / "nan_mass.pmx"
        filepath.write_bytes(data)
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
        imported = set(bpy.data.objects.keys()) - self.initial_data["objects"]
        self.assertTrue(imported)
        warnings = self._warnings()
        self.assertTrue(any(
            "PMX parse" in message and "mass" in message and
            "replaced with neutral values" in message
            for message in warnings
        ))

    def test_non_finite_rigid_body_position_imports_with_warning(self):
        position_y = float("inf")
        for bone_index_size in (2, 4):
            with self.subTest(bone_index_size=bone_index_size):
                report_start = len(tuple(bpy.context.window_manager.reports))
                data = pmx_with_rigid_body(1.0, name_universal="腰", position_y=position_y,
                                           encoding="utf-16-le", bone_index_size=bone_index_size)
                filepath = self.directory / f"inf_pos_{bone_index_size}.pmx"
                filepath.write_bytes(data)
                self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
                imported = set(bpy.data.objects.keys()) - self.initial_data["objects"]
                self.assertTrue(imported)
                warnings = self._warnings(report_start)
                self.assertTrue(any(
                    "PMX parse" in message and "position.y" in message and
                    "replaced with neutral values" in message
                    for message in warnings
                ))

    def test_truncated_rigid_body_name_reports_number_without_name(self):
        name = "Truncated"
        data = pmx_with_rigid_body(1.0, name_local=name)
        truncated = data[:data.index(name.encode("utf-8")) + 1]
        message = self.rigid_body_parse_error(truncated)
        self.assertIn("Rigid body #1/1, field name_local", message)
        self.assertIn("String length exceeds remaining data", message)

    def test_valid_file_without_armature_finishes(self):
        filepath = self.directory / "valid.pmx"
        filepath.write_bytes(pmx_with_rigid_body(1.0))
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(filepath)), {'FINISHED'})
        imported = set(bpy.data.objects.keys()) - self.initial_data["objects"]
        self.assertTrue(imported)
        self.assertNotIn('ARMATURE', {bpy.data.objects[name].type for name in imported})

    def test_shape_size_cleanup_survives_undo_redo_reopen_and_export(self):
        source = self.directory / "boundary.pmx"
        source.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes())
        bpy.ops.ed.undo_push()
        bpy.ops.ed.undo_push()
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(source)), {'FINISHED'})
        warnings = self._warnings()
        self.assertTrue(any(
            "PMX parse" in message and "shape_size" in message and
            "forwarded unchanged" in message
            for message in warnings
        ))
        self.assertTrue(any("normalized to 0" in message for message in warnings))
        self._assert_finite_shape_sizes()

        imported_data = self._data_snapshot()
        bpy.ops.ed.undo_push(message="PMX boundary import")
        self.assertEqual(bpy.ops.ed.undo(), {'FINISHED'})
        self.assertEqual(self._data_snapshot(), self.initial_data)
        self.assertEqual(bpy.ops.ed.redo(), {'FINISHED'})
        self.assertEqual(self._data_snapshot(), imported_data)
        self._assert_finite_shape_sizes()

        blend_path = self.directory / "boundary.blend"
        bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
        bpy.ops.wm.open_mainfile(filepath=str(blend_path))
        self._assert_finite_shape_sizes()

        self._select_imported_mesh()
        exported = self.directory / "exported.pmx"
        self.assertEqual(bpy.ops.wm.pmx_export(filepath=str(exported)), {'FINISHED'})
        self.assertTrue(exported.exists())

        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(exported)), {'FINISHED'})
        self._assert_finite_shape_sizes()

    def test_export_rejects_persisted_non_finite_shape_size(self):
        source = self.directory / "boundary.pmx"
        source.write_bytes(minimal_pmx_with_non_finite_unused_shape_sizes())
        self.assertEqual(bpy.ops.wm.pmx_import(filepath=str(source)), {'FINISHED'})
        self._select_imported_mesh()
        self._physics_definition()["rigid_bodies"][0]["shape_size"][1] = float("nan")
        exported = self.directory / "invalid_export.pmx"
        with self.assertRaisesRegex(RuntimeError, "valid retained mmd_physics_definition"):
            bpy.ops.wm.pmx_export(filepath=str(exported))
        self.assertFalse(exported.exists())


if __name__ == '__main__':
    unittest.main(argv=[__file__])
