# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Blender add-on: named selection sets ("markers") on mesh domains.

Box-select in edit mode and save the selection as a named boolean
attribute (``selset_<name>``); recall it later, or let an MCP agent read
it through the ``blender_read`` "mesh_selection" kind.
"""

__all__ = (
    "register",
    "unregister",
)

import bpy
import bmesh  # pylint: disable=import-error

_ATTR_PREFIX = "selset_"
# BMesh custom-data layer names use a fixed 64-byte UTF-8 buffer.
_MAX_ATTR_NAME_BYTES = 64

_SUPPORTED_DOMAINS = ("POINT", "EDGE", "FACE")
_BM_LAYER_DOMAINS = _SUPPORTED_DOMAINS + ("CORNER",)

# tool_settings.mesh_select_mode takes a 3-bool tuple (use_vert/edge/face);
# bmesh's own select_mode takes a set. Two formats, two tables.
_TOOL_SELECT_MODE_BY_DOMAIN = {
    "POINT": (True, False, False),
    "EDGE": (False, True, False),
    "FACE": (False, False, True),
}
_BM_SELECT_MODE_BY_DOMAIN = {
    "POINT": {'VERT'},
    "EDGE": {'EDGE'},
    "FACE": {'FACE'},
}


def _attr_name(set_name):
    return _ATTR_PREFIX + set_name


def _single_select_domain(context):
    select_mode = context.tool_settings.mesh_select_mode
    active = [
        domain for index, domain in enumerate(_SUPPORTED_DOMAINS)
        if select_mode[index]
    ]
    return active[0] if len(active) == 1 else None


def _active_mesh(context):
    obj = context.active_object
    if obj is None or obj.type != 'MESH':
        return None
    return obj


def _find_set_attributes(mesh, set_name):
    wanted = _attr_name(set_name)
    return [
        (attr, attr.domain) for attr in mesh.attributes
        if attr.name == wanted and attr.data_type == 'BOOLEAN'
        and attr.domain in _SUPPORTED_DOMAINS
    ]


def _existing_sets(mesh):
    """Return [(set_name, domain)] for every supported marker attribute, sorted."""
    found = []
    for attr in mesh.attributes:
        if (attr.name.startswith(_ATTR_PREFIX) and attr.data_type == 'BOOLEAN'
                and attr.domain in _SUPPORTED_DOMAINS):
            found.append((attr.name[len(_ATTR_PREFIX):], attr.domain))
    return sorted(found)


def _domain_elems(elems_owner, domain):
    """Element collection for a domain, accepting either a bmesh or a mesh."""
    if isinstance(elems_owner, bmesh.types.BMesh):
        return {
            "POINT": elems_owner.verts,
            "EDGE": elems_owner.edges,
            "FACE": elems_owner.faces,
        }[domain]
    return {
        "POINT": elems_owner.vertices,
        "EDGE": elems_owner.edges,
        "FACE": elems_owner.polygons,
    }[domain]


def _boolean_layers(bm, domain):
    return {
        "POINT": bm.verts.layers.bool,
        "EDGE": bm.edges.layers.bool,
        "FACE": bm.faces.layers.bool,
        "CORNER": bm.loops.layers.bool,
    }[domain]


def _boolean_layer(bm, domain, name, create):
    layers = _boolean_layers(bm, domain)
    return layers.get(name) or (layers.new(name) if create else None)


def _find_bmesh_markers(bm, set_name):
    wanted = _attr_name(set_name)
    found = []
    for domain in _SUPPORTED_DOMAINS:
        layer = _boolean_layer(bm, domain, wanted, False)
        if layer is not None:
            found.append((domain, layer))
    return found


def _clear_selection(elems_owner):
    is_bmesh = isinstance(elems_owner, bmesh.types.BMesh)
    for domain in _SUPPORTED_DOMAINS:
        elems = _domain_elems(elems_owner, domain)
        if is_bmesh:
            for elem in elems:
                elem.select = False
        else:
            elems.foreach_set("select", [False] * len(elems))


class MESHMARKER_OT_save_set(bpy.types.Operator):
    bl_idname = "mesh_markers.save_set"
    bl_label = "保存当前选择为标记"
    bl_description = (
        "把当前选中的顶点/边/面写入命名布尔属性 selset_<名称>；"
        "同名集合会被当前选择覆盖"
    )
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _active_mesh(context) is not None

    def execute(self, context):
        obj = _active_mesh(context)
        wm = context.window_manager
        set_name = (wm.mesh_marker_name or "").strip()
        if not set_name:
            self.report({'ERROR'}, "请先在「名称」输入框填写标记名")
            return {'CANCELLED'}

        in_edit = obj.mode == 'EDIT'
        attr = _attr_name(set_name)
        if len(attr.encode("utf-8")) > _MAX_ATTR_NAME_BYTES:
            self.report(
                {'ERROR'},
                f"标记「{set_name}」生成的属性名超过 {_MAX_ATTR_NAME_BYTES} UTF-8 字节上限，未保存标记",
            )
            return {'CANCELLED'}
        existing_attributes = [item for item in obj.data.attributes if item.name == attr]
        if any(item.data_type != 'BOOLEAN' for item in existing_attributes):
            self.report(
                {'ERROR'},
                f"属性「{attr}」已存在且不是布尔类型，未保存标记",
            )
            return {'CANCELLED'}

        domain = _single_select_domain(context)
        if domain is None:
            self.report({'ERROR'}, "请只启用顶点、边或面中的一种选择模式")
            return {'CANCELLED'}
        marked = 0

        if in_edit:
            bm = bmesh.from_edit_mesh(obj.data)
            for key in _BM_LAYER_DOMAINS:
                if key == domain:
                    continue
                layers = _boolean_layers(bm, key)
                old_layer = layers.get(attr)
                if old_layer is not None:
                    layers.remove(old_layer)
            layer = _boolean_layer(bm, domain, attr, True)
            if layer is None:
                self.report({'ERROR'}, "无法创建属性层")
                return {'CANCELLED'}
            for elem in _domain_elems(bm, domain):
                value = bool(elem.select)
                elem[layer] = value
                marked += int(value)
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        else:
            mesh = obj.data
            attribute = next((
                item for item in mesh.attributes
                if item.name == attr and item.data_type == 'BOOLEAN'
                and item.domain == domain
            ), None)
            attribute_pointer = attribute.as_pointer() if attribute is not None else None
            for item in list(mesh.attributes):
                if (item.name == attr and item.data_type == 'BOOLEAN'
                        and item.as_pointer() != attribute_pointer):
                    mesh.attributes.remove(item)
            if attribute is None:
                attribute = mesh.attributes.new(attr, 'BOOLEAN', domain)
            elems = _domain_elems(mesh, domain)
            values = [1 if elem.select else 0 for elem in elems]
            attribute.data.foreach_set("value", values)
            marked = sum(values)
            mesh.update()

        self.report({'INFO'}, f"已保存标记「{set_name}」（{domain} 域，选中 {marked} 个）")
        return {'FINISHED'}


class MESHMARKER_OT_recall_set(bpy.types.Operator):
    bl_idname = "mesh_markers.recall_set"
    bl_label = "召回标记"
    bl_description = "按标记恢复选中状态；编辑模式下会同步切换选择模式"
    bl_options = {'REGISTER', 'UNDO'}

    name: bpy.props.StringProperty(name="标记名")

    @classmethod
    def poll(cls, context):
        return _active_mesh(context) is not None

    def execute(self, context):
        obj = _active_mesh(context)
        set_name = self.name or ""
        if not set_name:
            return {'CANCELLED'}
        in_edit = obj.mode == 'EDIT'

        if in_edit:
            bm = bmesh.from_edit_mesh(obj.data)
            markers = _find_bmesh_markers(bm, set_name)
            if not markers:
                self.report({'ERROR'}, f"标记「{set_name}」不存在")
                return {'CANCELLED'}
            if len(markers) > 1:
                self.report({'ERROR'}, f"标记「{set_name}」存在于多个域，无法唯一确定")
                return {'CANCELLED'}
            domain, layer = markers[0]
            _clear_selection(bm)
            context.tool_settings.mesh_select_mode = _TOOL_SELECT_MODE_BY_DOMAIN[domain]
            bm.select_mode = _BM_SELECT_MODE_BY_DOMAIN[domain]
            selected = 0
            for elem in _domain_elems(bm, domain):
                value = bool(elem[layer])
                elem.select = value
                selected += int(value)
            bm.select_flush_mode()
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        else:
            mesh = obj.data
            markers = _find_set_attributes(mesh, set_name)
            if not markers:
                self.report({'ERROR'}, f"标记「{set_name}」不存在")
                return {'CANCELLED'}
            if len(markers) > 1:
                self.report({'ERROR'}, f"标记「{set_name}」存在于多个域，无法唯一确定")
                return {'CANCELLED'}
            attribute, domain = markers[0]
            _clear_selection(mesh)
            elems = _domain_elems(mesh, domain)
            values = [1 if attribute.data[index].value else 0 for index in range(len(elems))]
            elems.foreach_set("select", values)
            selected = sum(values)
            mesh.update()

        self.report({'INFO'}, f"已按标记「{set_name}」恢复选择（{selected} 个）")
        return {'FINISHED'}


class MESHMARKER_OT_delete_set(bpy.types.Operator):
    bl_idname = "mesh_markers.delete_set"
    bl_label = "删除标记"
    bl_description = "删除命名标记属性（网格数据不变）"
    bl_options = {'REGISTER', 'UNDO'}

    name: bpy.props.StringProperty(name="标记名")

    @classmethod
    def poll(cls, context):
        return _active_mesh(context) is not None

    def execute(self, context):
        obj = _active_mesh(context)
        set_name = self.name or ""
        if not set_name:
            return {'CANCELLED'}
        if obj.mode == 'EDIT':
            bm = bmesh.from_edit_mesh(obj.data)
            markers = _find_bmesh_markers(bm, set_name)
            if not markers:
                self.report({'ERROR'}, f"标记「{set_name}」不存在")
                return {'CANCELLED'}
            if len(markers) > 1:
                self.report({'ERROR'}, f"标记「{set_name}」存在于多个域，无法唯一确定")
                return {'CANCELLED'}
            domain, layer = markers[0]
            _boolean_layers(bm, domain).remove(layer)
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        else:
            markers = _find_set_attributes(obj.data, set_name)
            if not markers:
                self.report({'ERROR'}, f"标记「{set_name}」不存在")
                return {'CANCELLED'}
            if len(markers) > 1:
                self.report({'ERROR'}, f"标记「{set_name}」存在于多个域，无法唯一确定")
                return {'CANCELLED'}
            attribute, _domain = markers[0]
            obj.data.attributes.remove(attribute)
        self.report({'INFO'}, f"已删除标记「{set_name}」")
        return {'FINISHED'}


class MESHMARKER_PT_main(bpy.types.Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "标记"
    bl_label = "网格标记"

    def draw(self, context):
        layout = self.layout
        obj = _active_mesh(context)
        if obj is None:
            layout.label(text="请选择一个网格物体", icon='INFO')
            return

        wm = context.window_manager
        layout.prop(wm, "mesh_marker_name", text="名称")
        layout.operator("mesh_markers.save_set", icon='ADD')

        sets = _existing_sets(obj.data)
        if not sets:
            layout.label(text="暂无标记（编辑模式框选后保存）", icon='INFO')
            return
        box = layout.box()
        for set_name, domain in sets:
            row = box.row(align=True)
            row.label(text=f"{set_name} ({domain})")
            recall = row.operator("mesh_markers.recall_set", text="", icon='RESTRICT_SELECT_OFF')
            recall.name = set_name
            delete = row.operator("mesh_markers.delete_set", text="", icon='X')
            delete.name = set_name


classes = (
    MESHMARKER_OT_save_set,
    MESHMARKER_OT_recall_set,
    MESHMARKER_OT_delete_set,
    MESHMARKER_PT_main,
)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.WindowManager.mesh_marker_name = bpy.props.StringProperty(
        name="标记名",
        description="保存/召回标记时使用的名称（属性名会加 selset_ 前缀）",
    )


def unregister():
    del bpy.types.WindowManager.mesh_marker_name
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
