/* SPDX-FileCopyrightText: 2026 MuAnChen
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors/io
 *
 * MMD render features for imported PMX models, plus their own "MMD Render"
 * N-panel tab in the View3D sidebar (kept separate from "MMD Physics").
 *
 * Currently this provides two independent previews, kept in separate sidebar
 * sub-panels so they never share materials or modifiers:
 *
 * 1. PMX toon-edge (outline), rebuilt to match `mmd_tools`
 *    (operators/material.py: `EdgePreviewSetup`) exactly:
 *
 * - The original PMX material is never modified. Edge geometry is a *separate*
 *   material appended after all original slots, plus one `Solidify` modifier
 *   whose `material_offset` shifts generated back-faces into those new slots.
 * - Edge width comes from `thickness * vertex_group_weight`, where the weight is
 *   `mmd_edge_scale * material_edge_weight * 0.02` (PMX per-vertex edge scale
 *   times the PMX per-material edge size).
 * - The edge material's shader is the `MMDEdgePreview` node group: a
 *   Light Path / Backfacing test that keeps the flipped shell visible only from
 *   camera rays, mixing a Transparent BSDF with a Background of the edge color.
 *
 * 2. Basic toon (`基础三渲二`): an EEVEE Shader-to-RGB hard-shadow group
 *    applied to original PMX materials (never to `mmd_edge.*` slots). Base
 *    texture Color drives light/dark/overall plus attach colors. Principled
 *    Alpha, its default, or real image alpha drives a Transparent Mix Shader.
 *    Applying also sets the scene look to AgX High Contrast. This is an
 *    optional preview, not the PMX import default.
 */

#include "io_mmd_render_ops.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#include "DNA_colorband_types.h"
#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_modifier_types.h"
#include "DNA_node_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"

#include "BKE_attribute.hh"
#include "BKE_colorband.hh"
#include "BKE_context.hh"
#include "BKE_deform.hh"
#include "BKE_idprop.hh"
#include "BKE_image.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_main_invariants.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_tree_update.hh"
#include "BKE_object.hh"
#include "BKE_object_deform.h"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "BLI_index_range.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_offset_indices.hh"
#include "BLI_span.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"
#include "BLI_virtual_array.hh"

#include "BLT_translation.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "MEM_guardedalloc.h"

#include "IMB_imbuf_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "importer/pmx_import_material.hh"

namespace blender {

namespace {

using io::pmx::kMMDEdgeMaterialPrefix;
using io::pmx::kMMDEdgePreviewName;
using io::pmx::kMMDEdgePreviewNodeGroup;
using io::pmx::kPMXEdgeScaleGroup;
using io::pmx::read_pmx_material_edge_data;

/* mmd_tools multiplies the PMX edge size by this constant before using it as a
 * Solidify vertex-group weight (operators/material.py:
 * `weight = scale * weight * 0.02`). */
constexpr float kEdgeWeightScale = 0.02f;
/* mmd_tools keeps a small non-zero base thickness so the shell never collapses
 * onto the original faces (`mod.thickness_vertex_group = 1e-3`). */
constexpr float kEdgeThicknessVertexGroupBase = 1e-3f;
/* mmd_tools derives Solidify thickness from the model root Empty display size
 * (`scale = 0.2 * empty_display_size`). */
constexpr float kEdgeThicknessFromRootScale = 0.2f;
/* PMX import default scale, used when a model root Empty is unavailable. */
constexpr float kEdgeThicknessFallback = 0.08f;
/* Use a neutral, broadly useful outline color for the preview. PMX edge color
 * is still parsed as metadata, but does not override this default appearance. */
constexpr std::array<float, 4> kDefaultEdgeColor = {0.0f, 0.0f, 0.0f, 1.0f};

/* Basic toon (`基础三渲二`) preview — independent of the edge shell. */
constexpr const char *kBasicToonNodeGroup = "基础三渲二";
constexpr const char *kBasicToonGroupNodeName = "基础三渲二";
constexpr const char *kBasicToonFrameName = "MMD Toon Frame";
constexpr const char *kBasicToonAlphaMixName = "MMD Toon Alpha Mix";
constexpr const char *kBasicToonAlphaValueName = "MMD Toon Alpha Value";
constexpr const char *kBasicToonTransparentName = "MMD Toon Transparent";
constexpr const char *kOriginalSurfaceOutputProperty = "mmd_toon_original_surface_output";
constexpr const char *kOriginalSurfaceNodeProperty = "mmd_toon_original_surface_node";
constexpr const char *kOriginalSurfaceSocketProperty = "mmd_toon_original_surface_socket";
constexpr const char *kOriginalBlendMethodProperty = "mmd_toon_original_blend_method";
constexpr const char *kOriginalSurfaceRenderMethodProperty = "mmd_toon_original_surface_render_method";
constexpr const char *kPMXBaseTextureNodeName = "PMX Base Texture";
constexpr const char *kAgXViewTransform = "AgX";
constexpr const char *kAgXHighContrastLook = "AgX - High Contrast";
constexpr float kToonLightSat = 1.2f;
constexpr float kToonLightVal = 1.5f;
constexpr float kToonDarkSat = 2.0f;
constexpr float kToonDarkVal = 0.0f;
constexpr float kToonOverallSat = 2.0f;
constexpr float kToonOverallVal = 0.5f;
constexpr float kToonOverallGamma = 1.0f;
constexpr float kToonRampStops[3][5] = {
    {1.0f, 1.0f, 1.0f, 1.0f, 0.05091f},
    {0.62417f, 0.62417f, 0.62417f, 1.0f, 0.07818f},
    {0.0f, 0.0f, 0.0f, 1.0f, 0.09455f},
};

/* ----------------------------------------------------------------- */
/* Panel language. Shared with the MMD Physics panel so both sidebar  */
/* tabs follow one setting.                                          */
/* ----------------------------------------------------------------- */

constexpr const char *kPanelLanguageProperty = "mmd_physics_panel_language";

enum class MMDRenderPanelLanguage : int {
  Chinese = 0,
  English = 1,
  Japanese = 2,
};

static const EnumPropertyItem mmd_render_panel_language_items[] = {
    {int(MMDRenderPanelLanguage::Chinese), "CHINESE", 0, "中文", "使用中文界面"},
    {int(MMDRenderPanelLanguage::English), "ENGLISH", 0, "English", "Use the English interface"},
    {int(MMDRenderPanelLanguage::Japanese), "JAPANESE", 0, "日本語", "日本語のインターフェースを使用"},
    {0, nullptr, 0, nullptr, nullptr},
};

struct MMDRenderPanelText {
  const char *language;
  const char *toon_edge;
  const char *create_edge;
  const char *clean_edge;
  const char *status_format;
  const char *basic_toon;
  const char *create_toon;
  const char *clean_toon;
  const char *toon_status_format;
  const char *repair_alpha;
  const char *repair_alpha_status_format;
  const char *no_model;
  const char *mmd_tools_hint;
};

const MMDRenderPanelText &mmd_render_panel_text(const MMDRenderPanelLanguage language)
{
  static const MMDRenderPanelText chinese = {
      "语言",
      "描边预览",
      "生成描边",
      "清除描边",
      "可描边网格: %d / %d",
      "基础三渲二",
      "套用三渲二",
      "清除三渲二",
      "可套用材质: %d / %d",
      "修复透明",
      "待修复材质: %d",
      "请选择一个 PMX 模型",
      "该模型可能由 mmd_tools 插件导入；MMD Render 仅支持内置导入器。请删除后用 文件 > 导入 > PMX 重新导入",
  };
  static const MMDRenderPanelText english = {
      "Language",
      "Toon Edge Preview",
      "Create Edge",
      "Clean Edge",
      "Edge-capable meshes: %d / %d",
      "Basic Toon",
      "Apply Toon",
      "Clean Toon",
      "Toon-capable materials: %d / %d",
      "Repair Alpha",
      "Materials to repair: %d",
      "Select a PMX model",
      "This model may have been imported by the mmd_tools add-on; MMD Render only supports the "
      "built-in importer. Delete it and re-import via File > Import > PMX",
  };
  static const MMDRenderPanelText japanese = {
      "言語",
      "輪郭プレビュー",
      "輪郭を作成",
      "輪郭を削除",
      "輪郭可能メッシュ: %d / %d",
      "基本トゥーン",
      "トゥーンを適用",
      "トゥーンを削除",
      "適用可能マテリアル: %d / %d",
      "透明度を修復",
      "修復対象マテリアル: %d",
      "PMX モデルを選択してください",
      "このモデルは mmd_tools アドオンでインポートされた可能性があります。MMD Render は内蔵インポー"
      "ターのみ対応します。削除して ファイル > インポート > PMX から再インポートしてください",
  };
  switch (language) {
    case MMDRenderPanelLanguage::English:
      return english;
    case MMDRenderPanelLanguage::Japanese:
      return japanese;
    case MMDRenderPanelLanguage::Chinese:
      break;
  }
  return chinese;
}

MMDRenderPanelLanguage scene_mmd_render_panel_language(Scene *scene)
{
  if (scene != nullptr) {
    if (IDProperty *props = IDP_GetProperties(&scene->id)) {
      if (IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, kPanelLanguageProperty, IDP_INT)) {
        return MMDRenderPanelLanguage(std::clamp(IDP_int_get(prop), 0, 2));
      }
    }
  }
  return MMDRenderPanelLanguage::Chinese;
}

void scene_mmd_render_panel_language_set(Scene *scene, const MMDRenderPanelLanguage language)
{
  if (scene == nullptr) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&scene->id);
  const int value = std::clamp(int(language), 0, 2);
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, kPanelLanguageProperty, IDP_INT);
  if (prop != nullptr) {
    IDP_int_set(prop, value);
  }
  else {
    IDP_AddToGroup(props, IDP_NewInt(value, kPanelLanguageProperty));
  }
}

wmOperatorStatus mmd_render_set_panel_language_exec(bContext *C, wmOperator *op)
{
  scene_mmd_render_panel_language_set(
      CTX_data_scene(C), MMDRenderPanelLanguage(RNA_enum_get(op->ptr, "language")));
  return OPERATOR_FINISHED;
}

/* ----------------------------------------------------------------- */
/* Model resolution.                                                 */
/* ----------------------------------------------------------------- */

/** Walk up the parent chain to the top-most ancestor of `object`. */
Object *model_root_of(Object *object)
{
  if (object == nullptr) {
    return nullptr;
  }
  Object *root = object;
  /* Bound the walk so a corrupt parent cycle cannot hang the UI. */
  for (int step = 0; step < 64 && root->parent != nullptr; step++) {
    root = root->parent;
  }
  return root;
}

/**
 * True when the object carries mmd_tools' import marker. The mmd_tools add-on
 * writes a "mmd_tools_version" ID property on its model root; our own importer
 * never does. Used to explain why a model imported by drag-and-drop (which
 * mmd_tools' own file handler can capture) is not recognized by this panel.
 */
bool object_imported_by_mmd_tools(const Object *object)
{
  if (object == nullptr) {
    return false;
  }
  const IDProperty *props = object->id.properties;
  return props != nullptr && IDP_GetPropertyFromGroup_null(props, "mmd_tools_version") != nullptr;
}

/**
 * True when the mesh carries PMX material metadata. This is what separates
 * imported PMX geometry from helper or hand-made meshes in the same hierarchy.
 */
bool mesh_has_pmx_edge_data(Object *object)
{
  if (object == nullptr || object->type != OB_MESH) {
    return false;
  }
  for (const int slot : IndexRange(object->totcol)) {
    Material *material = BKE_object_material_get(object, short(slot + 1));
    if (material == nullptr) {
      continue;
    }
    bool enabled = false;
    std::array<float, 4> color{};
    float weight = 1.0f;
    if (read_pmx_material_edge_data(*material, enabled, color, weight)) {
      return true;
    }
  }
  return false;
}

/** Collect every PMX mesh that shares a model root with `active`. */
Vector<Object *> collect_model_meshes(Main *bmain, Object *active)
{
  Vector<Object *> meshes;
  Object *root = model_root_of(active);
  if (bmain == nullptr || root == nullptr) {
    return meshes;
  }
  for (Object &object : bmain->objects) {
    if (object.type != OB_MESH) {
      continue;
    }
    if (model_root_of(&object) != root) {
      continue;
    }
    if (!mesh_has_pmx_edge_data(&object)) {
      continue;
    }
    meshes.append(&object);
  }
  return meshes;
}

/** Solidify thickness for one model, matching mmd_tools' root-Empty convention. */
float model_edge_thickness(Object *root)
{
  if (root != nullptr && root->type == OB_EMPTY && std::isfinite(root->empty_drawsize) &&
      root->empty_drawsize > 0.0f)
  {
    return kEdgeThicknessFromRootScale * root->empty_drawsize;
  }
  return kEdgeThicknessFallback;
}

/* ----------------------------------------------------------------- */
/* MMDEdgePreview node group.                                        */
/* ----------------------------------------------------------------- */

bNode *add_shader_node(bNodeTree &ntree, const int type, const float x, const float y)
{
  bNode *node = bke::node_add_static_node(nullptr, ntree, type);
  node->location[0] = x;
  node->location[1] = y;
  return node;
}

bNode *add_math_node(
    bNodeTree &ntree, const int operation, const float x, const float y, const bool muted)
{
  bNode *node = add_shader_node(ntree, SH_NODE_MATH, x, y);
  node->custom1 = operation;
  if (muted) {
    node->flag |= NODE_MUTED;
  }
  return node;
}

/**
 * Build (or reuse) the `MMDEdgePreview` shader node group.
 *
 * The topology mirrors mmd_tools' `__get_edge_preview_shader`, including the two
 * intentionally muted nodes: the `MAXIMUM` math node (so only "Is Camera Ray"
 * reaches the comparison) and the legacy `Mix` node (so `Color` passes straight
 * through to the Background shader).
 */
bNodeTree *ensure_edge_preview_node_group(Main *bmain)
{
  if (bmain == nullptr) {
    return nullptr;
  }
  if (ID *existing = BKE_libblock_find_name(bmain, ID_NT, kMMDEdgePreviewNodeGroup)) {
    bNodeTree *group = reinterpret_cast<bNodeTree *>(existing);
    /* Reuse a previously built group, exactly like mmd_tools does. */
    if (group->nodes.first() != nullptr) {
      return group;
    }
  }

  bNodeTree *group = bke::node_tree_add_tree(bmain, kMMDEdgePreviewNodeGroup, "ShaderNodeTree");
  if (group == nullptr) {
    return nullptr;
  }

  /* mmd_tools lays nodes out on a (210, 220) grid. */
  const auto grid_x = [](const float x) { return x * 210.0f; };
  const auto grid_y = [](const float y) { return y * 220.0f; };

  /* Interface sockets, in mmd_tools' creation order: Color, Alpha, then Shader. */
  bNodeTreeInterfaceSocket *io_color = group->tree_interface.add_socket(
      "Color", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_alpha = group->tree_interface.add_socket(
      "Alpha", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_shader = group->tree_interface.add_socket(
      "Shader", "", "NodeSocketShader", NODE_INTERFACE_SOCKET_OUTPUT, nullptr);
  if (io_color == nullptr || io_alpha == nullptr || io_shader == nullptr) {
    return nullptr;
  }
  /* mmd_tools clamps any socket whose name ends with "Alpha" to [0, 1]. */
  if (auto *alpha_data = static_cast<bNodeSocketValueFloat *>(io_alpha->socket_data)) {
    alpha_data->min = 0.0f;
    alpha_data->max = 1.0f;
  }

  bNode *group_input = bke::node_add_node(nullptr, *group, "NodeGroupInput"_ustr);
  bNode *group_output = bke::node_add_node(nullptr, *group, "NodeGroupOutput"_ustr);
  group_input->location[0] = grid_x(-5.0f);
  group_input->location[1] = grid_y(0.0f);
  group_output->location[0] = grid_x(3.0f);
  group_output->location[1] = grid_y(0.0f);

  /* Muted legacy Mix: passes Color1 through unchanged. */
  bNode *color_mix = add_shader_node(*group, SH_NODE_MIX_RGB_LEGACY, grid_x(-1.0f), grid_y(-1.5f));
  color_mix->flag |= NODE_MUTED;

  bNode *light_path = add_shader_node(*group, SH_NODE_LIGHT_PATH, grid_x(-3.0f), grid_y(1.5f));
  bNode *geometry = add_shader_node(*group, SH_NODE_NEW_GEOMETRY, grid_x(-3.0f), grid_y(0.0f));
  bNode *ray_max = add_math_node(*group, NODE_MATH_MAXIMUM, grid_x(-2.0f), grid_y(1.5f), true);
  bNode *front_test = add_math_node(
      *group, NODE_MATH_GREATER_THAN, grid_x(-1.0f), grid_y(1.0f), false);
  bNode *alpha_mul = add_math_node(
      *group, NODE_MATH_MULTIPLY, grid_x(0.0f), grid_y(1.0f), false);
  bNode *transparent = add_shader_node(
      *group, SH_NODE_BSDF_TRANSPARENT, grid_x(0.0f), grid_y(0.0f));
  bNode *background = add_shader_node(*group, SH_NODE_BACKGROUND, grid_x(0.0f), grid_y(-0.5f));
  bNode *mix_shader = add_shader_node(*group, SH_NODE_MIX_SHADER, grid_x(1.0f), grid_y(0.5f));

  /* Group interface sockets exist now; realize them on the I/O nodes. */
  BKE_main_ensure_invariants(*bmain, group->id);

  bNodeSocket *in_color = bke::node_find_socket(*group_input, SOCK_OUT, UString(io_color->identifier));
  bNodeSocket *in_alpha = bke::node_find_socket(*group_input, SOCK_OUT, UString(io_alpha->identifier));
  bNodeSocket *out_shader = bke::node_find_socket(
      *group_output, SOCK_IN, UString(io_shader->identifier));

  bNodeSocket *mix_color_1 = bke::node_find_socket(*color_mix, SOCK_IN, "Color1"_ustr);
  bNodeSocket *mix_color_out = bke::node_find_socket(*color_mix, SOCK_OUT, "Color"_ustr);
  bNodeSocket *camera_ray = bke::node_find_socket(*light_path, SOCK_OUT, "Is Camera Ray"_ustr);
  bNodeSocket *glossy_ray = bke::node_find_socket(*light_path, SOCK_OUT, "Is Glossy Ray"_ustr);
  bNodeSocket *backfacing = bke::node_find_socket(*geometry, SOCK_OUT, "Backfacing"_ustr);
  bNodeSocket *ray_max_a = bke::node_find_socket(*ray_max, SOCK_IN, "Value"_ustr);
  bNodeSocket *ray_max_b = bke::node_find_socket(*ray_max, SOCK_IN, "Value_001"_ustr);
  bNodeSocket *ray_max_out = bke::node_find_socket(*ray_max, SOCK_OUT, "Value"_ustr);
  bNodeSocket *front_a = bke::node_find_socket(*front_test, SOCK_IN, "Value"_ustr);
  bNodeSocket *front_b = bke::node_find_socket(*front_test, SOCK_IN, "Value_001"_ustr);
  bNodeSocket *front_out = bke::node_find_socket(*front_test, SOCK_OUT, "Value"_ustr);
  bNodeSocket *alpha_a = bke::node_find_socket(*alpha_mul, SOCK_IN, "Value"_ustr);
  bNodeSocket *alpha_b = bke::node_find_socket(*alpha_mul, SOCK_IN, "Value_001"_ustr);
  bNodeSocket *alpha_out = bke::node_find_socket(*alpha_mul, SOCK_OUT, "Value"_ustr);
  bNodeSocket *transparent_out = bke::node_find_socket(*transparent, SOCK_OUT, "BSDF"_ustr);
  bNodeSocket *background_color = bke::node_find_socket(*background, SOCK_IN, "Color"_ustr);
  bNodeSocket *background_out = bke::node_find_socket(*background, SOCK_OUT, "Background"_ustr);
  bNodeSocket *mix_fac = bke::node_find_socket(*mix_shader, SOCK_IN, "Fac"_ustr);
  bNodeSocket *mix_shader_1 = bke::node_find_socket(*mix_shader, SOCK_IN, "Shader"_ustr);
  bNodeSocket *mix_shader_2 = bke::node_find_socket(*mix_shader, SOCK_IN, "Shader_001"_ustr);
  bNodeSocket *mix_shader_out = bke::node_find_socket(*mix_shader, SOCK_OUT, "Shader"_ustr);

  const bNodeSocket *required_sockets[] = {
      in_color,     in_alpha,   out_shader,       mix_color_1,      mix_color_out,
      camera_ray,   glossy_ray, backfacing,       ray_max_a,        ray_max_b,
      ray_max_out,  front_a,    front_b,          front_out,        alpha_a,
      alpha_b,      alpha_out,  transparent_out,  background_color, background_out,
      mix_fac,      mix_shader_1, mix_shader_2,   mix_shader_out,
  };
  for (const bNodeSocket *socket : required_sockets) {
    if (socket == nullptr) {
      return nullptr;
    }
  }

  bke::node_add_link(*group, *group_input, *in_color, *color_mix, *mix_color_1);
  bke::node_add_link(*group, *light_path, *camera_ray, *ray_max, *ray_max_a);
  bke::node_add_link(*group, *light_path, *glossy_ray, *ray_max, *ray_max_b);
  bke::node_add_link(*group, *ray_max, *ray_max_out, *front_test, *front_a);
  bke::node_add_link(*group, *geometry, *backfacing, *front_test, *front_b);
  bke::node_add_link(*group, *front_test, *front_out, *alpha_mul, *alpha_a);
  bke::node_add_link(*group, *group_input, *in_alpha, *alpha_mul, *alpha_b);
  bke::node_add_link(*group, *alpha_mul, *alpha_out, *mix_shader, *mix_fac);
  bke::node_add_link(*group, *transparent, *transparent_out, *mix_shader, *mix_shader_1);
  bke::node_add_link(*group, *background, *background_out, *mix_shader, *mix_shader_2);
  bke::node_add_link(*group, *color_mix, *mix_color_out, *background, *background_color);
  bke::node_add_link(*group, *mix_shader, *mix_shader_out, *group_output, *out_shader);

  BKE_main_ensure_invariants(*bmain, group->id);
  return group;
}

/* ----------------------------------------------------------------- */
/* Basic toon (`基础三渲二`) — independent of the edge shell.        */
/* ----------------------------------------------------------------- */

void set_float_socket(bNodeSocket *socket, const float value)
{
  if (socket != nullptr) {
    socket->default_value_typed<bNodeSocketValueFloat>()->value = value;
  }
}

void configure_mix_rgba(bNode &node, const float factor)
{
  NodeShaderMix *storage = static_cast<NodeShaderMix *>(node.storage);
  if (storage != nullptr) {
    storage->data_type = SOCK_RGBA;
    storage->factor_mode = NODE_MIX_MODE_UNIFORM;
    storage->clamp_factor = 1;
    storage->clamp_result = 0;
    storage->blend_type = MA_RAMP_BLEND;
  }
  set_float_socket(bke::node_find_socket(node, SOCK_IN, "Factor_Float"_ustr), factor);
}

bNodeSocket *mix_in(bNode &node, const char *identifier)
{
  return bke::node_find_socket(node, SOCK_IN, UString(identifier));
}

bNodeSocket *mix_out_color(bNode &node)
{
  return bke::node_find_socket(node, SOCK_OUT, "Result_Color"_ustr);
}

void set_interface_float_default(bNodeTreeInterfaceSocket *socket, const float value)
{
  if (socket == nullptr) {
    return;
  }
  if (auto *data = static_cast<bNodeSocketValueFloat *>(socket->socket_data)) {
    data->value = value;
  }
}

void set_interface_rgba_default(
    bNodeTreeInterfaceSocket *socket, const float r, const float g, const float b, const float a)
{
  if (socket == nullptr) {
    return;
  }
  if (auto *data = static_cast<bNodeSocketValueRGBA *>(socket->socket_data)) {
    data->value[0] = r;
    data->value[1] = g;
    data->value[2] = b;
    data->value[3] = a;
  }
}

bool basic_toon_group_has_required_interface(bNodeTree &group)
{
  if (!STREQ(BKE_id_name(group.id), kBasicToonNodeGroup)) {
    return false;
  }
  const std::array<const char *, 5> color_inputs = {
      "光部颜色", "光部附着色", "暗部颜色", "暗部附着色", "整体颜色",
  };
  const std::array<const char *, 7> float_inputs = {
      "光部饱和度", "光部明度", "暗部饱和度", "暗部明度", "整体饱和度", "整体明度", "整体伽马",
  };
  std::array<bool, 5> color_inputs_found{};
  std::array<bool, 7> float_inputs_found{};
  int color_output_count = 0;
  bool valid = true;
  group.tree_interface.foreach_item(
      [&](const bNodeTreeInterfaceItem &item) {
        if (item.item_type != NodeTreeInterfaceItemType::Socket) {
          return true;
        }
        const auto &socket = *reinterpret_cast<const bNodeTreeInterfaceSocket *>(&item);
        if (socket.socket_type == nullptr) {
          return true;
        }
        const bool is_input = (socket.flag & NODE_INTERFACE_SOCKET_INPUT) != 0;
        const bool is_output = (socket.flag & NODE_INTERFACE_SOCKET_OUTPUT) != 0;
        if (is_input && STREQ(socket.socket_type, "NodeSocketColor")) {
          for (int i = 0; i < color_inputs.size(); i++) {
            if (STREQ(socket.name().c_str(), color_inputs[i])) {
              valid &= !color_inputs_found[i];
              color_inputs_found[i] = true;
            }
          }
        }
        if (is_input && STREQ(socket.socket_type, "NodeSocketFloat")) {
          for (int i = 0; i < float_inputs.size(); i++) {
            if (STREQ(socket.name().c_str(), float_inputs[i])) {
              valid &= !float_inputs_found[i];
              float_inputs_found[i] = true;
            }
          }
        }
        if (is_output && STREQ(socket.name().c_str(), "颜色") &&
            STREQ(socket.socket_type, "NodeSocketColor"))
        {
          color_output_count++;
        }
        return true;
      });
  return valid && color_output_count == 1 &&
         std::all_of(color_inputs_found.begin(), color_inputs_found.end(), [](bool found) {
           return found;
         }) &&
         std::all_of(float_inputs_found.begin(), float_inputs_found.end(), [](bool found) {
           return found;
         });
}

bNodeTree *ensure_basic_toon_node_group(Main *bmain)
{
  if (bmain == nullptr) {
    return nullptr;
  }
  if (ID *existing = BKE_libblock_find_name(bmain, ID_NT, kBasicToonNodeGroup)) {
    bNodeTree *group = reinterpret_cast<bNodeTree *>(existing);
    return group->nodes.first() != nullptr && basic_toon_group_has_required_interface(*group) ?
               group :
               nullptr;
  }

  bNodeTree *group = bke::node_tree_add_tree(bmain, kBasicToonNodeGroup, "ShaderNodeTree");
  if (group == nullptr) {
    return nullptr;
  }

  bNodeTreeInterfaceSocket *io_out = group->tree_interface.add_socket(
      "颜色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_OUTPUT, nullptr);
  bNodeTreeInterfaceSocket *io_light = group->tree_interface.add_socket(
      "光部颜色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_light_attach = group->tree_interface.add_socket(
      "光部附着色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_light_sat = group->tree_interface.add_socket(
      "光部饱和度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_light_val = group->tree_interface.add_socket(
      "光部明度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_dark = group->tree_interface.add_socket(
      "暗部颜色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_dark_attach = group->tree_interface.add_socket(
      "暗部附着色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_dark_sat = group->tree_interface.add_socket(
      "暗部饱和度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_dark_val = group->tree_interface.add_socket(
      "暗部明度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_all = group->tree_interface.add_socket(
      "整体颜色", "", "NodeSocketColor", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_all_sat = group->tree_interface.add_socket(
      "整体饱和度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_all_val = group->tree_interface.add_socket(
      "整体明度", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNodeTreeInterfaceSocket *io_gamma = group->tree_interface.add_socket(
      "整体伽马", "", "NodeSocketFloat", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  if (io_out == nullptr || io_light == nullptr || io_light_attach == nullptr ||
      io_light_sat == nullptr || io_light_val == nullptr || io_dark == nullptr ||
      io_dark_attach == nullptr || io_dark_sat == nullptr || io_dark_val == nullptr ||
      io_all == nullptr || io_all_sat == nullptr || io_all_val == nullptr || io_gamma == nullptr)
  {
    return nullptr;
  }

  set_interface_rgba_default(io_light, 0.9734f, 0.6584f, 0.5271f, 1.0f);
  set_interface_rgba_default(io_light_attach, 0.0f, 0.0f, 0.0f, 1.0f);
  set_interface_float_default(io_light_sat, kToonLightSat);
  set_interface_float_default(io_light_val, kToonLightVal);
  set_interface_rgba_default(io_dark, 0.9734f, 0.6584f, 0.5271f, 1.0f);
  set_interface_rgba_default(io_dark_attach, 0.0f, 0.0f, 0.0f, 1.0f);
  set_interface_float_default(io_dark_sat, kToonDarkSat);
  set_interface_float_default(io_dark_val, kToonDarkVal);
  set_interface_rgba_default(io_all, 0.5f, 0.5f, 0.5f, 1.0f);
  set_interface_float_default(io_all_sat, kToonOverallSat);
  set_interface_float_default(io_all_val, kToonOverallVal);
  set_interface_float_default(io_gamma, kToonOverallGamma);

  bNode *group_input = bke::node_add_node(nullptr, *group, "NodeGroupInput"_ustr);
  bNode *group_output = bke::node_add_node(nullptr, *group, "NodeGroupOutput"_ustr);
  group_input->location[0] = -900.0f;
  group_input->location[1] = 0.0f;
  group_output->location[0] = 1100.0f;
  group_output->location[1] = 80.0f;

  bNode *diffuse = add_shader_node(*group, SH_NODE_BSDF_DIFFUSE, -680.0f, 280.0f);
  bNode *to_rgb = add_shader_node(*group, SH_NODE_SHADERTORGB, -460.0f, 280.0f);
  bNode *ramp = add_shader_node(*group, SH_NODE_VALTORGB, -240.0f, 280.0f);
  bNode *hsv_light = add_shader_node(*group, SH_NODE_HUE_SAT, -680.0f, 40.0f);
  bNode *hsv_dark = add_shader_node(*group, SH_NODE_HUE_SAT, -680.0f, -180.0f);
  bNode *hsv_all = add_shader_node(*group, SH_NODE_HUE_SAT, -680.0f, -400.0f);
  bNode *mix_light = add_shader_node(*group, SH_NODE_MIX, -400.0f, 40.0f);
  bNode *mix_dark = add_shader_node(*group, SH_NODE_MIX, -400.0f, -180.0f);
  bNode *mix_ld = add_shader_node(*group, SH_NODE_MIX, 40.0f, 80.0f);
  bNode *mix_all = add_shader_node(*group, SH_NODE_MIX, 320.0f, 40.0f);
  bNode *gamma = add_shader_node(*group, SH_NODE_GAMMA, 560.0f, 80.0f);

  configure_mix_rgba(*mix_light, 0.5f);
  configure_mix_rgba(*mix_dark, 0.5f);
  configure_mix_rgba(*mix_ld, 0.5f);
  configure_mix_rgba(*mix_all, 0.5f);

  set_float_socket(bke::node_find_socket(*diffuse, SOCK_IN, "Roughness"_ustr), 0.0f);
  set_float_socket(bke::node_find_socket(*hsv_light, SOCK_IN, "Hue"_ustr), 0.5f);
  set_float_socket(bke::node_find_socket(*hsv_light, SOCK_IN, "Fac"_ustr), 1.0f);
  set_float_socket(bke::node_find_socket(*hsv_dark, SOCK_IN, "Hue"_ustr), 0.5f);
  set_float_socket(bke::node_find_socket(*hsv_dark, SOCK_IN, "Fac"_ustr), 1.0f);
  set_float_socket(bke::node_find_socket(*hsv_all, SOCK_IN, "Hue"_ustr), 0.5f);
  set_float_socket(bke::node_find_socket(*hsv_all, SOCK_IN, "Fac"_ustr), 1.0f);

  if (ColorBand *coba = static_cast<ColorBand *>(ramp->storage)) {
    BKE_colorband_init(coba, false);
    coba->ipotype = COLBAND_INTERP_CONSTANT;
    coba->tot = 3;
    for (const int i : IndexRange(3)) {
      coba->data[i].r = kToonRampStops[i][0];
      coba->data[i].g = kToonRampStops[i][1];
      coba->data[i].b = kToonRampStops[i][2];
      coba->data[i].a = kToonRampStops[i][3];
      coba->data[i].pos = kToonRampStops[i][4];
    }
  }

  BKE_main_ensure_invariants(*bmain, group->id);

  auto in_sock = [&](bNodeTreeInterfaceSocket *io) {
    return bke::node_find_socket(*group_input, SOCK_OUT, UString(io->identifier));
  };
  bNodeSocket *in_light = in_sock(io_light);
  bNodeSocket *in_light_attach = in_sock(io_light_attach);
  bNodeSocket *in_light_sat = in_sock(io_light_sat);
  bNodeSocket *in_light_val = in_sock(io_light_val);
  bNodeSocket *in_dark = in_sock(io_dark);
  bNodeSocket *in_dark_attach = in_sock(io_dark_attach);
  bNodeSocket *in_dark_sat = in_sock(io_dark_sat);
  bNodeSocket *in_dark_val = in_sock(io_dark_val);
  bNodeSocket *in_all = in_sock(io_all);
  bNodeSocket *in_all_sat = in_sock(io_all_sat);
  bNodeSocket *in_all_val = in_sock(io_all_val);
  bNodeSocket *in_gamma = in_sock(io_gamma);
  bNodeSocket *out_color = bke::node_find_socket(
      *group_output, SOCK_IN, UString(io_out->identifier));

  bNodeSocket *diff_bsdf = bke::node_find_socket(*diffuse, SOCK_OUT, "BSDF"_ustr);
  bNodeSocket *to_rgb_in = bke::node_find_socket(*to_rgb, SOCK_IN, "Shader"_ustr);
  bNodeSocket *to_rgb_out = bke::node_find_socket(*to_rgb, SOCK_OUT, "Color"_ustr);
  bNodeSocket *ramp_fac = bke::node_find_socket(*ramp, SOCK_IN, "Fac"_ustr);
  bNodeSocket *ramp_color = bke::node_find_socket(*ramp, SOCK_OUT, "Color"_ustr);

  bNodeSocket *hsv_l_col = bke::node_find_socket(*hsv_light, SOCK_IN, "Color"_ustr);
  bNodeSocket *hsv_l_sat = bke::node_find_socket(*hsv_light, SOCK_IN, "Saturation"_ustr);
  bNodeSocket *hsv_l_val = bke::node_find_socket(*hsv_light, SOCK_IN, "Value"_ustr);
  bNodeSocket *hsv_l_out = bke::node_find_socket(*hsv_light, SOCK_OUT, "Color"_ustr);
  bNodeSocket *hsv_d_col = bke::node_find_socket(*hsv_dark, SOCK_IN, "Color"_ustr);
  bNodeSocket *hsv_d_sat = bke::node_find_socket(*hsv_dark, SOCK_IN, "Saturation"_ustr);
  bNodeSocket *hsv_d_val = bke::node_find_socket(*hsv_dark, SOCK_IN, "Value"_ustr);
  bNodeSocket *hsv_d_out = bke::node_find_socket(*hsv_dark, SOCK_OUT, "Color"_ustr);
  bNodeSocket *hsv_a_col = bke::node_find_socket(*hsv_all, SOCK_IN, "Color"_ustr);
  bNodeSocket *hsv_a_sat = bke::node_find_socket(*hsv_all, SOCK_IN, "Saturation"_ustr);
  bNodeSocket *hsv_a_val = bke::node_find_socket(*hsv_all, SOCK_IN, "Value"_ustr);
  bNodeSocket *hsv_a_out = bke::node_find_socket(*hsv_all, SOCK_OUT, "Color"_ustr);

  bNodeSocket *mix_l_a = mix_in(*mix_light, "A_Color");
  bNodeSocket *mix_l_b = mix_in(*mix_light, "B_Color");
  bNodeSocket *mix_l_out = mix_out_color(*mix_light);
  bNodeSocket *mix_d_a = mix_in(*mix_dark, "A_Color");
  bNodeSocket *mix_d_b = mix_in(*mix_dark, "B_Color");
  bNodeSocket *mix_d_out = mix_out_color(*mix_dark);
  bNodeSocket *mix_ld_fac = mix_in(*mix_ld, "Factor_Float");
  bNodeSocket *mix_ld_a = mix_in(*mix_ld, "A_Color");
  bNodeSocket *mix_ld_b = mix_in(*mix_ld, "B_Color");
  bNodeSocket *mix_ld_out = mix_out_color(*mix_ld);
  bNodeSocket *mix_all_a = mix_in(*mix_all, "A_Color");
  bNodeSocket *mix_all_b = mix_in(*mix_all, "B_Color");
  bNodeSocket *mix_all_out = mix_out_color(*mix_all);

  bNodeSocket *gamma_col = bke::node_find_socket(*gamma, SOCK_IN, "Color"_ustr);
  bNodeSocket *gamma_g = bke::node_find_socket(*gamma, SOCK_IN, "Gamma"_ustr);
  bNodeSocket *gamma_out = bke::node_find_socket(*gamma, SOCK_OUT, "Color"_ustr);

  const bNodeSocket *required[] = {
      in_light,     in_light_attach, in_light_sat, in_light_val, in_dark,     in_dark_attach,
      in_dark_sat,  in_dark_val,     in_all,       in_all_sat,   in_all_val,  in_gamma,
      out_color,    diff_bsdf,       to_rgb_in,    to_rgb_out,   ramp_fac,    ramp_color,
      hsv_l_col,    hsv_l_sat,       hsv_l_val,    hsv_l_out,    hsv_d_col,   hsv_d_sat,
      hsv_d_val,    hsv_d_out,       hsv_a_col,    hsv_a_sat,    hsv_a_val,   hsv_a_out,
      mix_l_a,      mix_l_b,         mix_l_out,    mix_d_a,      mix_d_b,     mix_d_out,
      mix_ld_fac,   mix_ld_a,        mix_ld_b,     mix_ld_out,   mix_all_a,   mix_all_b,
      mix_all_out,  gamma_col,       gamma_g,      gamma_out,
  };
  for (const bNodeSocket *socket : required) {
    if (socket == nullptr) {
      return nullptr;
    }
  }

  bke::node_add_link(*group, *diffuse, *diff_bsdf, *to_rgb, *to_rgb_in);
  bke::node_add_link(*group, *to_rgb, *to_rgb_out, *ramp, *ramp_fac);

  bke::node_add_link(*group, *group_input, *in_light, *hsv_light, *hsv_l_col);
  bke::node_add_link(*group, *group_input, *in_light_sat, *hsv_light, *hsv_l_sat);
  bke::node_add_link(*group, *group_input, *in_light_val, *hsv_light, *hsv_l_val);
  bke::node_add_link(*group, *hsv_light, *hsv_l_out, *mix_light, *mix_l_a);
  bke::node_add_link(*group, *group_input, *in_light_attach, *mix_light, *mix_l_b);

  bke::node_add_link(*group, *group_input, *in_dark, *hsv_dark, *hsv_d_col);
  bke::node_add_link(*group, *group_input, *in_dark_sat, *hsv_dark, *hsv_d_sat);
  bke::node_add_link(*group, *group_input, *in_dark_val, *hsv_dark, *hsv_d_val);
  bke::node_add_link(*group, *hsv_dark, *hsv_d_out, *mix_dark, *mix_d_a);
  bke::node_add_link(*group, *group_input, *in_dark_attach, *mix_dark, *mix_d_b);

  bke::node_add_link(*group, *ramp, *ramp_color, *mix_ld, *mix_ld_fac);
  bke::node_add_link(*group, *mix_light, *mix_l_out, *mix_ld, *mix_ld_a);
  bke::node_add_link(*group, *mix_dark, *mix_d_out, *mix_ld, *mix_ld_b);

  bke::node_add_link(*group, *group_input, *in_all, *hsv_all, *hsv_a_col);
  bke::node_add_link(*group, *group_input, *in_all_sat, *hsv_all, *hsv_a_sat);
  bke::node_add_link(*group, *group_input, *in_all_val, *hsv_all, *hsv_a_val);
  bke::node_add_link(*group, *mix_ld, *mix_ld_out, *mix_all, *mix_all_a);
  bke::node_add_link(*group, *hsv_all, *hsv_a_out, *mix_all, *mix_all_b);

  bke::node_add_link(*group, *mix_all, *mix_all_out, *gamma, *gamma_col);
  bke::node_add_link(*group, *group_input, *in_gamma, *gamma, *gamma_g);
  bke::node_add_link(*group, *gamma, *gamma_out, *group_output, *out_color);

  BKE_main_ensure_invariants(*bmain, group->id);
  return group;
}

bool material_is_edge_slot(const Material &material)
{
  return STRPREFIX(material.id.name + 2, kMMDEdgeMaterialPrefix);
}

bNode *find_named_node(bNodeTree &ntree, const char *name)
{
  return bke::node_find_node_by_name(ntree, name);
}

bNode *find_group_node(bNodeTree &ntree, const bNodeTree *group)
{
  for (bNode &node : ntree.nodes) {
    if (node.type_legacy == NODE_GROUP && node.id == &group->id) {
      return &node;
    }
  }
  return nullptr;
}

bNode *find_output_node(bNodeTree &ntree)
{
  for (bNode &node : ntree.nodes) {
    if (node.type_legacy == SH_NODE_OUTPUT_MATERIAL && (node.flag & NODE_DO_OUTPUT)) {
      return &node;
    }
  }
  return nullptr;
}

bNode *find_basic_toon_group_node(bNodeTree &ntree)
{
  bNode *found = nullptr;
  for (bNode &node : ntree.nodes) {
    if (node.type_legacy != NODE_GROUP || node.id == nullptr) {
      continue;
    }
    bNodeTree &group = *reinterpret_cast<bNodeTree *>(node.id);
    if (!STREQ(BKE_id_name(group.id), kBasicToonNodeGroup)) {
      continue;
    }
    if (found != nullptr) {
      return nullptr;
    }
    found = &node;
  }
  return found;
}

bNode *find_unique_basic_toon_group_node(bNodeTree &ntree,
                                         const bNodeTree *expected_group,
                                         bool &r_valid)
{
  r_valid = true;
  bNode *found = nullptr;
  for (bNode &node : ntree.nodes) {
    if (node.type_legacy != NODE_GROUP) {
      continue;
    }
    const bool reserved_name = STRPREFIX(node.name, kBasicToonGroupNodeName);
    if (node.id == nullptr) {
      if (reserved_name) {
        r_valid = false;
        return nullptr;
      }
      continue;
    }
    bNodeTree &group = *reinterpret_cast<bNodeTree *>(node.id);
    const bool toon_group = STREQ(BKE_id_name(group.id), kBasicToonNodeGroup);
    if (!toon_group && !reserved_name) {
      continue;
    }
    if (found != nullptr || (expected_group != nullptr && node.id != &expected_group->id)) {
      r_valid = false;
      return nullptr;
    }
    found = &node;
  }
  return found;
}

int count_socket_links(bNodeTree &ntree, const bNodeSocket &socket)
{
  int count = 0;
  for (bNodeLink &link : ntree.links) {
    if (link.tosock == &socket) {
      count++;
    }
  }
  return count;
}

bNodeLink *find_socket_link(bNodeTree &ntree, const bNodeSocket &socket)
{
  for (bNodeLink &link : ntree.links) {
    if (link.tosock == &socket) {
      return &link;
    }
  }
  return nullptr;
}

bNode *find_principled_node(bNodeTree &ntree)
{
  for (bNode &node : ntree.nodes) {
    if (node.type_legacy == SH_NODE_BSDF_PRINCIPLED) {
      return &node;
    }
  }
  return nullptr;
}

void unlink_socket_inputs(bNodeTree &ntree, bNodeSocket &socket)
{
  Vector<bNodeLink *> doomed;
  for (bNodeLink &link : ntree.links) {
    if (link.tosock == &socket) {
      doomed.append(&link);
    }
  }
  for (bNodeLink *link : doomed) {
    bke::node_remove_link(&ntree, *link);
  }
}

void apply_toon_socket_defaults(bNode &group_node)
{
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "光部饱和度"), kToonLightSat);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "光部明度"), kToonLightVal);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "暗部饱和度"), kToonDarkSat);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "暗部明度"), kToonDarkVal);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "整体饱和度"), kToonOverallSat);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "整体明度"), kToonOverallVal);
  set_float_socket(bke::node_find_enabled_input_socket(group_node, "整体伽马"), kToonOverallGamma);
}

struct ToonAlphaSource {
  bNode *owner = nullptr;
  bNodeSocket *socket = nullptr;
  float value = 1.0f;

  bool is_linked() const
  {
    return owner != nullptr && socket != nullptr;
  }
};

enum class ToonAlphaGraphState {
  NotTooned,
  Direct,
  Wired,
  Broken,
  InvalidGraph,
};

struct ToonAlphaGraph {
  bNode *group_node = nullptr;
  bNode *output = nullptr;
  bNodeSocket *surface = nullptr;
  bNodeSocket *group_color = nullptr;
  bNode *mix = nullptr;
  bNode *transparent = nullptr;
  bNode *value = nullptr;
  ToonAlphaSource alpha_source;
  bool has_alpha = false;
};

bool wire_toon_alpha_mix(bNodeTree &ntree,
                         bNode &output,
                         bNodeSocket &surface,
                         bNode &group_node,
                         bNodeSocket &group_color,
                         const ToonAlphaSource &alpha_source);

bool validate_toon_alpha_nodes(
    bNodeTree &ntree, const ToonAlphaSource &alpha_source, bNode **r_mix, bNode **r_transparent,
    bNode **r_value)
{
  *r_mix = find_named_node(ntree, kBasicToonAlphaMixName);
  *r_transparent = find_named_node(ntree, kBasicToonTransparentName);
  *r_value = find_named_node(ntree, kBasicToonAlphaValueName);
  if (*r_mix != nullptr) {
    if ((*r_mix)->type_legacy != SH_NODE_MIX_SHADER ||
        bke::node_find_socket(**r_mix, SOCK_IN, "Fac"_ustr) == nullptr ||
        bke::node_find_socket(**r_mix, SOCK_IN, "Shader"_ustr) == nullptr ||
        bke::node_find_socket(**r_mix, SOCK_IN, "Shader_001"_ustr) == nullptr ||
        bke::node_find_socket(**r_mix, SOCK_OUT, "Shader"_ustr) == nullptr)
    {
      return false;
    }
  }
  if (*r_transparent != nullptr) {
    if ((*r_transparent)->type_legacy != SH_NODE_BSDF_TRANSPARENT ||
        bke::node_find_socket(**r_transparent, SOCK_OUT, "BSDF"_ustr) == nullptr)
    {
      return false;
    }
  }
  if (!alpha_source.is_linked() && *r_value != nullptr) {
    if ((*r_value)->type_legacy != SH_NODE_VALUE ||
        bke::node_find_socket(**r_value, SOCK_OUT, "Value"_ustr) == nullptr)
    {
      return false;
    }
  }
  return true;
}

bool find_toon_alpha_source(bNodeTree &ntree, ToonAlphaSource &r_source);
bool basic_toon_group_has_required_interface(bNodeTree &group);
ToonAlphaGraphState inspect_toon_alpha_graph(Material &material, ToonAlphaGraph &r_graph);

bNode *find_node_by_identifier(bNodeTree &ntree, const int32_t identifier)
{
  if (identifier <= 0) {
    return nullptr;
  }
  for (bNode &node : ntree.nodes) {
    if (node.identifier == identifier) {
      return &node;
    }
  }
  return nullptr;
}

bool has_original_surface_properties(const bNodeTree &ntree)
{
  const IDProperty *props = ntree.id.properties;
  return props != nullptr &&
         IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceOutputProperty, IDP_INT) != nullptr &&
         IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceNodeProperty, IDP_INT) != nullptr &&
         IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceSocketProperty, IDP_STRING) != nullptr;
}

bool has_original_surface_record(const bNodeTree &ntree)
{
  const IDProperty *props = ntree.id.properties;
  return props != nullptr &&
         (IDP_GetPropertyFromGroup(props, kOriginalSurfaceOutputProperty) != nullptr ||
          IDP_GetPropertyFromGroup(props, kOriginalSurfaceNodeProperty) != nullptr ||
          IDP_GetPropertyFromGroup(props, kOriginalSurfaceSocketProperty) != nullptr);
}

void set_id_property_int(IDProperty *props, const char *name, const int value)
{
  if (IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, name, IDP_INT)) {
    IDP_int_set(prop, value);
  }
  else {
    if (IDProperty *prop = IDP_GetPropertyFromGroup(props, name)) {
      IDP_FreeFromGroup(props, prop);
    }
    IDP_AddToGroup(props, IDP_NewInt(value, name));
  }
}

void set_id_property_string(IDProperty *props, const char *name, const char *value)
{
  if (IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, name, IDP_STRING)) {
    IDP_AssignString(prop, value);
  }
  else {
    if (IDProperty *prop = IDP_GetPropertyFromGroup(props, name)) {
      IDP_FreeFromGroup(props, prop);
    }
    IDP_AddToGroup(props, IDP_NewString(value, name));
  }
}

struct ToonRenderModeRecord {
  eMaterial_BlendMethod blend_method;
  eMaterial_SurfaceRenderMethod surface_render_method;
};

enum class ToonRenderModeRecordState {
  None,
  Valid,
  Invalid,
};

ToonRenderModeRecordState read_original_render_mode(const bNodeTree &ntree,
                                                    ToonRenderModeRecord &r_record)
{
  const IDProperty *props = ntree.id.properties;
  const IDProperty *blend = props != nullptr ?
                                IDP_GetPropertyFromGroup(props, kOriginalBlendMethodProperty) :
                                nullptr;
  const IDProperty *surface = props != nullptr ?
                                   IDP_GetPropertyFromGroup(
                                       props, kOriginalSurfaceRenderMethodProperty) :
                                   nullptr;
  if (blend == nullptr && surface == nullptr) {
    return ToonRenderModeRecordState::None;
  }
  if (blend == nullptr || surface == nullptr || blend->type != IDP_INT ||
      surface->type != IDP_INT)
  {
    return ToonRenderModeRecordState::Invalid;
  }
  const int blend_value = IDP_int_get(blend);
  const int surface_value = IDP_int_get(surface);
  if ((blend_value != MA_BM_SOLID && blend_value != MA_BM_CLIP &&
       blend_value != MA_BM_HASHED && blend_value != MA_BM_BLEND) ||
      (surface_value != MA_SURFACE_METHOD_DEFERRED &&
       surface_value != MA_SURFACE_METHOD_FORWARD))
  {
    return ToonRenderModeRecordState::Invalid;
  }
  r_record.blend_method = eMaterial_BlendMethod(blend_value);
  r_record.surface_render_method = eMaterial_SurfaceRenderMethod(surface_value);
  return ToonRenderModeRecordState::Valid;
}

void save_original_render_mode(bNodeTree &ntree, const Material &material)
{
  IDProperty *props = IDP_GetProperties(&ntree.id);
  if (props != nullptr &&
      (IDP_GetPropertyFromGroup(props, kOriginalBlendMethodProperty) != nullptr ||
       IDP_GetPropertyFromGroup(props, kOriginalSurfaceRenderMethodProperty) != nullptr))
  {
    return;
  }
  props = IDP_EnsureProperties(&ntree.id);
  set_id_property_int(props, kOriginalBlendMethodProperty, int(material.blend_method));
  set_id_property_int(
      props, kOriginalSurfaceRenderMethodProperty, int(material.surface_render_method));
}

void clear_original_surface_properties(bNodeTree &ntree)
{
  IDProperty *props = IDP_GetProperties(&ntree.id);
  if (props == nullptr) {
    return;
  }
  for (const char *name : {
           kOriginalSurfaceOutputProperty,
           kOriginalSurfaceNodeProperty,
           kOriginalSurfaceSocketProperty,
           kOriginalBlendMethodProperty,
           kOriginalSurfaceRenderMethodProperty,
       })
  {
    if (IDProperty *prop = IDP_GetPropertyFromGroup(props, name)) {
      IDP_FreeFromGroup(props, prop);
    }
  }
}

void save_original_surface(bNodeTree &ntree,
                           bNode &output,
                           bNodeSocket &surface,
                           const bool allow_save)
{
  if (!allow_save || has_original_surface_properties(ntree)) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&ntree.id);
  set_id_property_int(props, kOriginalSurfaceOutputProperty, output.identifier);
  bNodeLink *link = count_socket_links(ntree, surface) == 1 ? find_socket_link(ntree, surface) :
                                                            nullptr;
  if (link != nullptr && link->fromnode != nullptr && link->fromsock != nullptr) {
    set_id_property_int(props, kOriginalSurfaceNodeProperty, link->fromnode->identifier);
    set_id_property_string(props, kOriginalSurfaceSocketProperty, link->fromsock->identifier);
  }
  else {
    set_id_property_int(props, kOriginalSurfaceNodeProperty, 0);
    set_id_property_string(props, kOriginalSurfaceSocketProperty, "");
  }
}

bool attach_toon_node(bNodeTree &ntree,
                      bNode &node,
                      bNode &frame,
                      const bool layout,
                      const float x,
                      const float y)
{
  if (node.parent != &frame) {
    bke::node_detach_node(ntree, node);
    bke::node_attach_node(ntree, node, frame);
    node.location[0] = x;
    node.location[1] = y;
    return true;
  }
  if (layout) {
    node.location[0] = x;
    node.location[1] = y;
  }
  return false;
}

bNode *ensure_toon_frame(bNodeTree &ntree, bNode &output, bool &r_created)
{
  r_created = false;
  bNode *frame = find_named_node(ntree, kBasicToonFrameName);
  if (frame != nullptr) {
    return frame->type_legacy == NODE_FRAME ? frame : nullptr;
  }
  frame = add_shader_node(
      ntree, NODE_FRAME, output.location[0] - 760.0f, output.location[1] + 200.0f);
  if (frame == nullptr) {
    return nullptr;
  }
  STRNCPY_UTF8(frame->name, kBasicToonFrameName);
  STRNCPY_UTF8(frame->label, kBasicToonGroupNodeName);
  r_created = true;
  return frame;
}

bool organize_toon_nodes(bNodeTree &ntree, bNode &frame, bNode &group_node, const bool layout)
{
  bool changed = attach_toon_node(ntree, group_node, frame, layout, 0.0f, 240.0f);
  if (bNode *mix = find_named_node(ntree, kBasicToonAlphaMixName)) {
    changed |= attach_toon_node(ntree, *mix, frame, layout, 360.0f, 240.0f);
  }
  if (bNode *transparent = find_named_node(ntree, kBasicToonTransparentName)) {
    changed |= attach_toon_node(ntree, *transparent, frame, layout, 0.0f, -120.0f);
  }
  if (bNode *value = find_named_node(ntree, kBasicToonAlphaValueName)) {
    changed |= attach_toon_node(ntree, *value, frame, layout, 0.0f, 420.0f);
  }
  return changed;
}

enum class BasicToonApplyPreflight {
  NotApplicable,
  Applicable,
  Invalid,
};

bool basic_toon_group_node_has_required_sockets(bNode &group_node)
{
  const char *color_inputs[] = {
      "光部颜色", "光部附着色", "暗部颜色", "暗部附着色", "整体颜色",
  };
  for (const char *name : color_inputs) {
    if (bke::node_find_enabled_input_socket(group_node, name) == nullptr) {
      return false;
    }
  }
  const char *float_inputs[] = {
      "光部饱和度", "光部明度", "暗部饱和度", "暗部明度", "整体饱和度", "整体明度", "整体伽马",
  };
  for (const char *name : float_inputs) {
    if (bke::node_find_enabled_input_socket(group_node, name) == nullptr) {
      return false;
    }
  }
  return bke::node_find_enabled_output_socket(group_node, "颜色") != nullptr;
}

BasicToonApplyPreflight preflight_basic_toon_apply(Material &material, bNodeTree *group)
{
  if (material_is_edge_slot(material) || material.nodetree == nullptr) {
    return BasicToonApplyPreflight::NotApplicable;
  }
  if (group != nullptr && !basic_toon_group_has_required_interface(*group)) {
    return BasicToonApplyPreflight::Invalid;
  }
  bNodeTree &ntree = *material.nodetree;
  bNode *base = find_named_node(ntree, kPMXBaseTextureNodeName);
  if (base == nullptr) {
    return BasicToonApplyPreflight::NotApplicable;
  }
  if (base->type_legacy != SH_NODE_TEX_IMAGE) {
    return BasicToonApplyPreflight::Invalid;
  }
  bNode *output = find_output_node(ntree);
  if (output == nullptr) {
    return BasicToonApplyPreflight::Invalid;
  }
  bNodeSocket *base_color = bke::node_find_socket(*base, SOCK_OUT, "Color"_ustr);
  bNodeSocket *surface = bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr);
  if (base_color == nullptr || surface == nullptr) {
    return BasicToonApplyPreflight::Invalid;
  }
  ToonAlphaGraph existing_graph;
  if (inspect_toon_alpha_graph(material, existing_graph) == ToonAlphaGraphState::InvalidGraph) {
    return BasicToonApplyPreflight::Invalid;
  }
  ToonAlphaSource alpha_source;
  if (find_toon_alpha_source(ntree, alpha_source)) {
    bNode *mix = nullptr;
    bNode *transparent = nullptr;
    bNode *value = nullptr;
    if (!validate_toon_alpha_nodes(ntree, alpha_source, &mix, &transparent, &value)) {
      return BasicToonApplyPreflight::Invalid;
    }
  }
  bNode *frame = find_named_node(ntree, kBasicToonFrameName);
  if (frame != nullptr && frame->type_legacy != NODE_FRAME) {
    return BasicToonApplyPreflight::Invalid;
  }
  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(ntree, group, group_valid);
  if (!group_valid) {
    return BasicToonApplyPreflight::Invalid;
  }
  if (group_node != nullptr) {
    bNodeTree &node_group = *reinterpret_cast<bNodeTree *>(group_node->id);
    if (!basic_toon_group_has_required_interface(node_group) ||
        !basic_toon_group_node_has_required_sockets(*group_node))
    {
      return BasicToonApplyPreflight::Invalid;
    }
  }
  return BasicToonApplyPreflight::Applicable;
}

bool apply_basic_toon_to_material(Main *bmain, Material &material, bNodeTree *group)
{
  if (material_is_edge_slot(material) || material.nodetree == nullptr || group == nullptr ||
      !basic_toon_group_has_required_interface(*group))
  {
    return false;
  }
  bNodeTree &ntree = *material.nodetree;
  bNode *base = find_named_node(ntree, kPMXBaseTextureNodeName);
  bNode *output = find_output_node(ntree);
  if (base == nullptr || base->type_legacy != SH_NODE_TEX_IMAGE || output == nullptr) {
    return false;
  }
  bNodeSocket *base_color = bke::node_find_socket(*base, SOCK_OUT, "Color"_ustr);
  bNodeSocket *surface = bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr);
  if (base_color == nullptr || surface == nullptr) {
    return false;
  }
  ToonAlphaGraph existing_graph;
  if (inspect_toon_alpha_graph(material, existing_graph) == ToonAlphaGraphState::InvalidGraph) {
    return false;
  }

  ToonAlphaSource alpha_source;
  const bool has_alpha = find_toon_alpha_source(ntree, alpha_source);
  bNode *mix = nullptr;
  bNode *transparent = nullptr;
  bNode *value = nullptr;
  if (has_alpha && !validate_toon_alpha_nodes(ntree, alpha_source, &mix, &transparent, &value)) {
    return false;
  }

  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(ntree, group, group_valid);
  if (!group_valid) {
    return false;
  }
  const bool had_toon_nodes = group_node != nullptr ||
                              find_named_node(ntree, kBasicToonAlphaMixName) != nullptr ||
                              find_named_node(ntree, kBasicToonTransparentName) != nullptr;
  const bool group_node_created = group_node == nullptr;
  if (group_node_created) {
    group_node = bke::node_add_node(nullptr, ntree, "ShaderNodeGroup"_ustr);
    if (group_node == nullptr) {
      return false;
    }
    STRNCPY_UTF8(group_node->name, kBasicToonGroupNodeName);
    STRNCPY_UTF8(group_node->label, kBasicToonGroupNodeName);
    group_node->location[0] = output->location[0] - 280.0f;
    group_node->location[1] = output->location[1] + 40.0f;
    group_node->id = &group->id;
    id_us_plus(&group->id);
    BKE_ntree_update_tag_node_property(&ntree, group_node);
    BKE_main_ensure_invariants(*bmain, ntree.id);
  }

  const char *color_inputs[] = {
      "光部颜色", "光部附着色", "暗部颜色", "暗部附着色", "整体颜色",
  };
  bNodeSocket *color_sockets[5];
  for (int i = 0; i < 5; i++) {
    color_sockets[i] = bke::node_find_enabled_input_socket(*group_node, color_inputs[i]);
    if (color_sockets[i] == nullptr) {
      if (group_node_created) {
        bke::node_remove_node(bmain, ntree, *group_node, true);
      }
      return false;
    }
  }
  const char *float_inputs[] = {
      "光部饱和度", "光部明度", "暗部饱和度", "暗部明度", "整体饱和度", "整体明度", "整体伽马",
  };
  for (const char *name : float_inputs) {
    if (bke::node_find_enabled_input_socket(*group_node, name) == nullptr) {
      if (group_node_created) {
        bke::node_remove_node(bmain, ntree, *group_node, true);
      }
      return false;
    }
  }
  bNodeSocket *group_color = bke::node_find_enabled_output_socket(*group_node, "颜色");
  if (group_color == nullptr) {
    if (group_node_created) {
      bke::node_remove_node(bmain, ntree, *group_node, true);
    }
    return false;
  }

  bool frame_created = false;
  bNode *frame = ensure_toon_frame(ntree, *output, frame_created);
  if (frame == nullptr) {
    if (group_node_created) {
      bke::node_remove_node(bmain, ntree, *group_node, true);
    }
    return false;
  }

  for (int i = 0; i < 5; i++) {
    unlink_socket_inputs(ntree, *color_sockets[i]);
    bke::node_add_link(ntree, *base, *base_color, *group_node, *color_sockets[i]);
  }
  apply_toon_socket_defaults(*group_node);

  if (!had_toon_nodes) {
    save_original_render_mode(ntree, material);
  }
  save_original_surface(ntree, *output, *surface, !had_toon_nodes);
  unlink_socket_inputs(ntree, *surface);
  if (has_alpha) {
    if (!wire_toon_alpha_mix(
            ntree, *output, *surface, *group_node, *group_color, alpha_source))
    {
      if (frame_created) {
        bke::node_remove_node(bmain, ntree, *frame, true);
      }
      if (group_node_created) {
        bke::node_remove_node(bmain, ntree, *group_node, true);
      }
      return false;
    }
  }
  else {
    bke::node_add_link(ntree, *group_node, *group_color, *output, *surface);
  }
  organize_toon_nodes(ntree, *frame, *group_node, frame_created);

  /* Keep the original shader disconnected so Clean can restore Surface. */
  BKE_main_ensure_invariants(*bmain, ntree.id);
  DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
  return true;
}

bool wire_toon_alpha_mix(bNodeTree &ntree,
                         bNode &output,
                         bNodeSocket &surface,
                         bNode &group_node,
                         bNodeSocket &group_color,
                         const ToonAlphaSource &alpha_source)
{
  bNode *mix = nullptr;
  bNode *trans = nullptr;
  bNode *value = nullptr;
  if (!validate_toon_alpha_nodes(ntree, alpha_source, &mix, &trans, &value)) {
    return false;
  }
  if (mix == nullptr) {
    mix = add_shader_node(
        ntree, SH_NODE_MIX_SHADER, output.location[0] - 180.0f, output.location[1]);
    STRNCPY_UTF8(mix->name, kBasicToonAlphaMixName);
    STRNCPY_UTF8(mix->label, kBasicToonAlphaMixName);
  }
  if (trans == nullptr) {
    trans = add_shader_node(
        ntree, SH_NODE_BSDF_TRANSPARENT, mix->location[0] - 200.0f, mix->location[1] - 80.0f);
    STRNCPY_UTF8(trans->name, kBasicToonTransparentName);
    STRNCPY_UTF8(trans->label, kBasicToonTransparentName);
  }
  bNodeSocket *mix_fac = bke::node_find_socket(*mix, SOCK_IN, "Fac"_ustr);
  bNodeSocket *mix_shader_1 = bke::node_find_socket(*mix, SOCK_IN, "Shader"_ustr);
  bNodeSocket *mix_shader_2 = bke::node_find_socket(*mix, SOCK_IN, "Shader_001"_ustr);
  bNodeSocket *mix_out = bke::node_find_socket(*mix, SOCK_OUT, "Shader"_ustr);
  bNodeSocket *trans_out = bke::node_find_socket(*trans, SOCK_OUT, "BSDF"_ustr);
  if (mix_fac == nullptr || mix_shader_1 == nullptr || mix_shader_2 == nullptr ||
      mix_out == nullptr || trans_out == nullptr)
  {
    return false;
  }
  if (!alpha_source.is_linked()) {
    if (value == nullptr) {
      value = add_shader_node(
          ntree, SH_NODE_VALUE, mix->location[0] - 200.0f, mix->location[1] + 80.0f);
      STRNCPY_UTF8(value->name, kBasicToonAlphaValueName);
      STRNCPY_UTF8(value->label, kBasicToonAlphaValueName);
    }
    bNodeSocket *value_out = bke::node_find_socket(*value, SOCK_OUT, "Value"_ustr);
    if (value_out == nullptr) {
      return false;
    }
    set_float_socket(value_out, alpha_source.value);
  }
  /* Repair may enter with a direct group link, so Surface must be unlinked too. */
  unlink_socket_inputs(ntree, surface);
  unlink_socket_inputs(ntree, *mix_fac);
  unlink_socket_inputs(ntree, *mix_shader_1);
  unlink_socket_inputs(ntree, *mix_shader_2);
  if (alpha_source.is_linked()) {
    bke::node_add_link(ntree, *alpha_source.owner, *alpha_source.socket, *mix, *mix_fac);
  }
  else {
    bNodeSocket *value_out = bke::node_find_socket(*value, SOCK_OUT, "Value"_ustr);
    bke::node_add_link(ntree, *value, *value_out, *mix, *mix_fac);
  }
  bke::node_add_link(ntree, *trans, *trans_out, *mix, *mix_shader_1);
  bke::node_add_link(ntree, group_node, group_color, *mix, *mix_shader_2);
  bke::node_add_link(ntree, *mix, *mix_out, output, surface);
  return true;
}

bool image_has_alpha_channel(Image *image)
{
  if (image == nullptr) {
    return false;
  }
  void *lock = nullptr;
  ImBuf *ibuf = BKE_image_acquire_ibuf(image, nullptr, &lock);
  const bool has_alpha = ibuf != nullptr && ibuf->can_contain_alpha();
  BKE_image_release_ibuf(image, ibuf, lock);
  return has_alpha;
}

/* Principled Alpha is authoritative; image alpha is a real-channel-only fallback. */
bool find_toon_alpha_source(bNodeTree &ntree, ToonAlphaSource &r_source)
{
  r_source = {};
  if (bNode *principled = find_principled_node(ntree)) {
    if (bNodeSocket *alpha = bke::node_find_enabled_input_socket(*principled, "Alpha")) {
      if (count_socket_links(ntree, *alpha) == 1) {
        if (bNodeLink *link = find_socket_link(ntree, *alpha)) {
          if (link->fromnode != nullptr && link->fromsock != nullptr) {
            r_source.owner = link->fromnode;
            r_source.socket = link->fromsock;
            return true;
          }
        }
      }
      if (auto *value = alpha->default_value_typed<bNodeSocketValueFloat>()) {
        r_source.value = value->value;
        return true;
      }
    }
  }
  if (bNode *base = find_named_node(ntree, kPMXBaseTextureNodeName)) {
    if (base->type_legacy == SH_NODE_TEX_IMAGE &&
        image_has_alpha_channel(reinterpret_cast<Image *>(base->id)))
    {
      if (bNodeSocket *alpha = bke::node_find_enabled_output_socket(*base, "Alpha")) {
        r_source.owner = base;
        r_source.socket = alpha;
        return true;
      }
    }
  }
  return false;
}

ToonAlphaGraphState inspect_toon_alpha_graph(Material &material, ToonAlphaGraph &r_graph)
{
  r_graph = {};
  if (material_is_edge_slot(material) || material.nodetree == nullptr) {
    return ToonAlphaGraphState::NotTooned;
  }
  bNodeTree &ntree = *material.nodetree;
  bool group_valid = false;
  r_graph.group_node = find_unique_basic_toon_group_node(ntree, nullptr, group_valid);
  if (!group_valid) {
    return ToonAlphaGraphState::InvalidGraph;
  }
  if (r_graph.group_node == nullptr) {
    return ToonAlphaGraphState::NotTooned;
  }
  r_graph.output = find_output_node(ntree);
  if (r_graph.output == nullptr) {
    return ToonAlphaGraphState::InvalidGraph;
  }
  bNodeTree &group = *reinterpret_cast<bNodeTree *>(r_graph.group_node->id);
  if (!basic_toon_group_has_required_interface(group)) {
    return ToonAlphaGraphState::InvalidGraph;
  }
  r_graph.surface = bke::node_find_socket(*r_graph.output, SOCK_IN, "Surface"_ustr);
  r_graph.group_color = bke::node_find_enabled_output_socket(*r_graph.group_node, "颜色");
  if (r_graph.surface == nullptr || r_graph.group_color == nullptr) {
    return ToonAlphaGraphState::InvalidGraph;
  }
  r_graph.has_alpha = find_toon_alpha_source(ntree, r_graph.alpha_source);
  if (!validate_toon_alpha_nodes(
          ntree, r_graph.alpha_source, &r_graph.mix, &r_graph.transparent, &r_graph.value))
  {
    return ToonAlphaGraphState::InvalidGraph;
  }
  if (r_graph.mix == nullptr) {
    const bNodeLink *surface_link = find_socket_link(ntree, *r_graph.surface);
    if (count_socket_links(ntree, *r_graph.surface) == 1 && surface_link != nullptr &&
        surface_link->fromnode == r_graph.group_node &&
        surface_link->fromsock == r_graph.group_color)
    {
      return ToonAlphaGraphState::Direct;
    }
    return ToonAlphaGraphState::Broken;
  }

  bNodeSocket *mix_fac = bke::node_find_socket(*r_graph.mix, SOCK_IN, "Fac"_ustr);
  bNodeSocket *mix_shader_1 = bke::node_find_socket(*r_graph.mix, SOCK_IN, "Shader"_ustr);
  bNodeSocket *mix_shader_2 = bke::node_find_socket(*r_graph.mix, SOCK_IN, "Shader_001"_ustr);
  bNodeSocket *mix_out = bke::node_find_socket(*r_graph.mix, SOCK_OUT, "Shader"_ustr);
  bNodeSocket *trans_out = r_graph.transparent != nullptr ?
                               bke::node_find_socket(*r_graph.transparent, SOCK_OUT, "BSDF"_ustr) :
                               nullptr;
  if (mix_fac == nullptr || mix_shader_1 == nullptr || mix_shader_2 == nullptr ||
      mix_out == nullptr || trans_out == nullptr || !r_graph.has_alpha)
  {
    return ToonAlphaGraphState::Broken;
  }

  const bNodeLink *surface_link = find_socket_link(ntree, *r_graph.surface);
  const bNodeLink *fac_link = find_socket_link(ntree, *mix_fac);
  const bNodeLink *shader_1_link = find_socket_link(ntree, *mix_shader_1);
  const bNodeLink *shader_2_link = find_socket_link(ntree, *mix_shader_2);
  if (surface_link == nullptr || surface_link->fromnode != r_graph.mix ||
      surface_link->fromsock != mix_out || shader_1_link == nullptr ||
      shader_1_link->fromnode != r_graph.transparent || shader_1_link->fromsock != trans_out ||
      shader_2_link == nullptr || shader_2_link->fromnode != r_graph.group_node ||
      shader_2_link->fromsock != r_graph.group_color || fac_link == nullptr ||
      count_socket_links(ntree, *r_graph.surface) != 1 ||
      count_socket_links(ntree, *mix_fac) != 1 ||
      count_socket_links(ntree, *mix_shader_1) != 1 ||
      count_socket_links(ntree, *mix_shader_2) != 1)
  {
    return ToonAlphaGraphState::Broken;
  }

  if (r_graph.alpha_source.is_linked()) {
    if (fac_link->fromnode != r_graph.alpha_source.owner ||
        fac_link->fromsock != r_graph.alpha_source.socket)
    {
      return ToonAlphaGraphState::Broken;
    }
  }
  else {
    bNodeSocket *value_out = r_graph.value != nullptr ?
                                 bke::node_find_socket(*r_graph.value, SOCK_OUT, "Value"_ustr) :
                                 nullptr;
    const auto *value =
        value_out != nullptr ? value_out->default_value_typed<bNodeSocketValueFloat>() : nullptr;
    if (fac_link->fromnode != r_graph.value || fac_link->fromsock != value_out ||
        value == nullptr || std::fabs(value->value - r_graph.alpha_source.value) > 1.0e-6f)
    {
      return ToonAlphaGraphState::Broken;
    }
  }
  return ToonAlphaGraphState::Wired;
}

enum class ToonAlphaRepairState {
  Repaired,
  AlreadyOk,
  NoAlphaSource,
  InvalidGraph,
  NotTooned,
};

bool toon_alpha_render_mode_is_valid(const Material &material)
{
  return material.blend_method == MA_BM_BLEND &&
         material.surface_render_method == MA_SURFACE_METHOD_FORWARD;
}

bool can_repair_toon_alpha_for_material(Material &material, bNodeTree *expected_group)
{
  ToonAlphaGraph graph;
  const ToonAlphaGraphState state = inspect_toon_alpha_graph(material, graph);
  if (state == ToonAlphaGraphState::NotTooned) {
    return true;
  }
  if (state == ToonAlphaGraphState::InvalidGraph) {
    return false;
  }
  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(
      *material.nodetree, expected_group, group_valid);
  if (!group_valid || group_node != graph.group_node) {
    return false;
  }
  bNode *frame = find_named_node(*material.nodetree, kBasicToonFrameName);
  if (frame != nullptr && frame->type_legacy != NODE_FRAME) {
    return false;
  }
  ToonRenderModeRecord render_mode;
  return read_original_render_mode(*material.nodetree, render_mode) !=
         ToonRenderModeRecordState::Invalid;
}

ToonAlphaRepairState repair_toon_alpha_for_material(Main *bmain,
                                                     Material &material,
                                                     bNodeTree *expected_group)
{
  ToonAlphaGraph graph;
  const ToonAlphaGraphState state = inspect_toon_alpha_graph(material, graph);
  if (state == ToonAlphaGraphState::NotTooned) {
    return ToonAlphaRepairState::NotTooned;
  }
  if (state == ToonAlphaGraphState::InvalidGraph) {
    return ToonAlphaRepairState::InvalidGraph;
  }
  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(
      *material.nodetree, expected_group, group_valid);
  if (!group_valid || group_node != graph.group_node) {
    return ToonAlphaRepairState::InvalidGraph;
  }
  if (state != ToonAlphaGraphState::Wired && !graph.has_alpha) {
    return ToonAlphaRepairState::NoAlphaSource;
  }

  bNodeTree &ntree = *material.nodetree;
  ToonRenderModeRecord mode_record;
  if (read_original_render_mode(ntree, mode_record) == ToonRenderModeRecordState::Invalid) {
    return ToonAlphaRepairState::InvalidGraph;
  }
  bool frame_created = false;
  bNode *frame = ensure_toon_frame(ntree, *graph.output, frame_created);
  if (frame == nullptr) {
    return ToonAlphaRepairState::InvalidGraph;
  }

  if (state == ToonAlphaGraphState::Wired) {
    bool changed = organize_toon_nodes(ntree, *frame, *graph.group_node, frame_created);
    if (!toon_alpha_render_mode_is_valid(material)) {
      save_original_render_mode(ntree, material);
      material.blend_method = MA_BM_BLEND;
      material.surface_render_method = MA_SURFACE_METHOD_FORWARD;
      changed = true;
    }
    if (changed) {
      BKE_main_ensure_invariants(*bmain, ntree.id);
      DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
      return ToonAlphaRepairState::Repaired;
    }
    return ToonAlphaRepairState::AlreadyOk;
  }

  if (!wire_toon_alpha_mix(ntree,
                           *graph.output,
                           *graph.surface,
                           *graph.group_node,
                           *graph.group_color,
                           graph.alpha_source))
  {
    if (frame_created) {
      bke::node_remove_node(bmain, ntree, *frame, true);
    }
    return ToonAlphaRepairState::InvalidGraph;
  }
  organize_toon_nodes(ntree, *frame, *graph.group_node, frame_created);
  if (!toon_alpha_render_mode_is_valid(material)) {
    save_original_render_mode(ntree, material);
  }
  /* Dithered alpha becomes noise; match the importer's blended overlap preview. */
  material.blend_method = MA_BM_BLEND;
  material.surface_render_method = MA_SURFACE_METHOD_FORWARD;
  BKE_main_ensure_invariants(*bmain, ntree.id);
  DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
  return ToonAlphaRepairState::Repaired;
}

/** Count tooned materials whose alpha graph or render mode needs repair. */
int count_toon_alpha_repairable(const Span<Material *> materials)
{
  int count = 0;
  for (Material *material : materials) {
    if (material == nullptr) {
      continue;
    }
    ToonAlphaGraph graph;
    const ToonAlphaGraphState state = inspect_toon_alpha_graph(*material, graph);
    const bool graph_needs_repair =
        (state == ToonAlphaGraphState::Broken || state == ToonAlphaGraphState::Direct) &&
        graph.has_alpha;
    const bool render_mode_needs_repair =
        state == ToonAlphaGraphState::Wired && !toon_alpha_render_mode_is_valid(*material);
    if (graph_needs_repair || render_mode_needs_repair) {
      count++;
    }
  }
  return count;
}

bool can_restore_principled_surface(Material &material)
{
  if (material.nodetree == nullptr) {
    return false;
  }
  bNodeTree &ntree = *material.nodetree;
  bNode *output = find_output_node(ntree);
  bNode *principled = find_principled_node(ntree);
  return output != nullptr && principled != nullptr &&
         bke::node_find_socket(*principled, SOCK_OUT, "BSDF"_ustr) != nullptr &&
         bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr) != nullptr;
}

bool can_restore_original_surface(Material &material,
                                  bNodeTree &ntree,
                                  bNode *fallback_output)
{
  IDProperty *props = IDP_GetProperties(&ntree.id);
  if (props != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceOutputProperty, IDP_INT) != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceNodeProperty, IDP_INT) != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceSocketProperty, IDP_STRING) != nullptr)
  {
    const int output_id = IDP_int_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceOutputProperty, IDP_INT));
    const int source_id = IDP_int_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceNodeProperty, IDP_INT));
    const char *socket_id = IDP_string_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceSocketProperty, IDP_STRING));
    bNode *output = find_node_by_identifier(ntree, output_id);
    if (output == nullptr) {
      output = fallback_output;
    }
    bNodeSocket *surface = output != nullptr ?
                               bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr) :
                               nullptr;
    if (surface == nullptr) {
      return false;
    }
    if (source_id == 0) {
      return true;
    }
    bNode *source = find_node_by_identifier(ntree, source_id);
    return source != nullptr &&
           bke::node_find_socket(*source, SOCK_OUT, UString(socket_id)) != nullptr;
  }
  if (has_original_surface_record(ntree)) {
    return false;
  }
  return can_restore_principled_surface(material);
}

bool restore_principled_surface(Main *bmain, Material &material)
{
  if (material.nodetree == nullptr) {
    return false;
  }
  bNodeTree &ntree = *material.nodetree;
  bNode *output = find_output_node(ntree);
  bNode *principled = find_principled_node(ntree);
  if (output == nullptr || principled == nullptr) {
    return false;
  }
  bNodeSocket *bsdf = bke::node_find_socket(*principled, SOCK_OUT, "BSDF"_ustr);
  bNodeSocket *surface = bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr);
  if (bsdf == nullptr || surface == nullptr) {
    return false;
  }
  unlink_socket_inputs(ntree, *surface);
  bke::node_add_link(ntree, *principled, *bsdf, *output, *surface);
  BKE_main_ensure_invariants(*bmain, ntree.id);
  DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
  return true;
}

bool restore_original_surface(Main *bmain,
                              Material &material,
                              bNodeTree &ntree,
                              bNode *fallback_output)
{
  IDProperty *props = IDP_GetProperties(&ntree.id);
  int output_id = 0;
  int source_id = 0;
  const char *socket_id = nullptr;
  if (props != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceOutputProperty, IDP_INT) != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceNodeProperty, IDP_INT) != nullptr &&
      IDP_GetPropertyTypeFromGroup(props, kOriginalSurfaceSocketProperty, IDP_STRING) != nullptr)
  {
    output_id = IDP_int_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceOutputProperty, IDP_INT));
    source_id = IDP_int_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceNodeProperty, IDP_INT));
    socket_id = IDP_string_get(IDP_GetPropertyTypeFromGroup(
        props, kOriginalSurfaceSocketProperty, IDP_STRING));
    bNode *output = find_node_by_identifier(ntree, output_id);
    if (output == nullptr) {
      output = fallback_output;
    }
    bNodeSocket *surface = output != nullptr ?
                               bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr) :
                               nullptr;
    if (surface != nullptr) {
      if (source_id == 0) {
        unlink_socket_inputs(ntree, *surface);
        BKE_main_ensure_invariants(*bmain, ntree.id);
        DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
        return true;
      }
      bNode *source = find_node_by_identifier(ntree, source_id);
      bNodeSocket *socket = source != nullptr ?
                               bke::node_find_socket(*source, SOCK_OUT, UString(socket_id)) :
                               nullptr;
      if (socket != nullptr) {
        unlink_socket_inputs(ntree, *surface);
        bke::node_add_link(ntree, *source, *socket, *output, *surface);
        BKE_main_ensure_invariants(*bmain, ntree.id);
        DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
        return true;
      }
    }
  }
  if (has_original_surface_record(ntree)) {
    return false;
  }
  return restore_principled_surface(bmain, material);
}

enum class BasicToonCleanResult {
  NotTooned,
  Cleaned,
  LegacyRenderMode,
  Failed,
};

BasicToonCleanResult validate_basic_toon_clean(Material &material, bNodeTree *group)
{
  if (material_is_edge_slot(material) || material.nodetree == nullptr) {
    return BasicToonCleanResult::NotTooned;
  }
  bNodeTree &ntree = *material.nodetree;
  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(ntree, group, group_valid);
  if (!group_valid) {
    return BasicToonCleanResult::Failed;
  }
  bNode *mix = find_named_node(ntree, kBasicToonAlphaMixName);
  bNode *trans = find_named_node(ntree, kBasicToonTransparentName);
  bNode *value = find_named_node(ntree, kBasicToonAlphaValueName);
  bNode *frame = find_named_node(ntree, kBasicToonFrameName);
  if (frame != nullptr && frame->type_legacy != NODE_FRAME) {
    frame = nullptr;
  }
  if (group_node == nullptr && mix == nullptr && trans == nullptr && value == nullptr &&
      frame == nullptr && !has_original_surface_properties(ntree))
  {
    return BasicToonCleanResult::NotTooned;
  }
  ToonRenderModeRecord render_mode;
  const ToonRenderModeRecordState render_mode_state =
      read_original_render_mode(ntree, render_mode);
  if (render_mode_state == ToonRenderModeRecordState::Invalid) {
    return BasicToonCleanResult::Failed;
  }
  if (!can_restore_original_surface(material, ntree, find_output_node(ntree))) {
    return BasicToonCleanResult::Failed;
  }
  if (render_mode_state == ToonRenderModeRecordState::None) {
    return BasicToonCleanResult::LegacyRenderMode;
  }
  return BasicToonCleanResult::Cleaned;
}

BasicToonCleanResult clean_basic_toon_from_material(Main *bmain,
                                                   Material &material,
                                                   bNodeTree *group)
{
  const BasicToonCleanResult preflight = validate_basic_toon_clean(material, group);
  if (preflight == BasicToonCleanResult::Failed ||
      preflight == BasicToonCleanResult::NotTooned)
  {
    return preflight;
  }
  bNodeTree &ntree = *material.nodetree;
  bool group_valid = false;
  bNode *group_node = find_unique_basic_toon_group_node(ntree, group, group_valid);
  if (!group_valid) {
    return BasicToonCleanResult::Failed;
  }
  bNode *mix = find_named_node(ntree, kBasicToonAlphaMixName);
  bNode *trans = find_named_node(ntree, kBasicToonTransparentName);
  bNode *value = find_named_node(ntree, kBasicToonAlphaValueName);
  bNode *frame = find_named_node(ntree, kBasicToonFrameName);
  if (frame != nullptr && frame->type_legacy != NODE_FRAME) {
    frame = nullptr;
  }
  if (group_node == nullptr && mix == nullptr && trans == nullptr && value == nullptr &&
      frame == nullptr && !has_original_surface_properties(ntree))
  {
    return BasicToonCleanResult::NotTooned;
  }
  ToonRenderModeRecord render_mode;
  const ToonRenderModeRecordState render_mode_state = read_original_render_mode(ntree, render_mode);
  if (render_mode_state == ToonRenderModeRecordState::Invalid) {
    return BasicToonCleanResult::Failed;
  }
  if (!restore_original_surface(bmain, material, ntree, find_output_node(ntree))) {
    return BasicToonCleanResult::Failed;
  }
  if (render_mode_state == ToonRenderModeRecordState::Valid) {
    material.blend_method = render_mode.blend_method;
    material.surface_render_method = render_mode.surface_render_method;
  }
  if (mix != nullptr && mix->type_legacy == SH_NODE_MIX_SHADER) {
    bke::node_remove_node(bmain, ntree, *mix, true);
  }
  if (trans != nullptr && trans->type_legacy == SH_NODE_BSDF_TRANSPARENT) {
    bke::node_remove_node(bmain, ntree, *trans, true);
  }
  if (value != nullptr && value->type_legacy == SH_NODE_VALUE) {
    bke::node_remove_node(bmain, ntree, *value, true);
  }
  if (group_node != nullptr) {
    bke::node_remove_node(bmain, ntree, *group_node, true);
  }
  if (frame != nullptr) {
    bke::node_remove_node(bmain, ntree, *frame, true);
  }
  clear_original_surface_properties(ntree);
  BKE_main_ensure_invariants(*bmain, ntree.id);
  DEG_id_tag_update(&material.id, ID_RECALC_SHADING);
  return BasicToonCleanResult::Cleaned;
}

bool mesh_has_pmx_base_texture(Object *object)
{
  if (object == nullptr || object->type != OB_MESH) {
    return false;
  }
  for (const int slot : IndexRange(object->totcol)) {
    Material *material = BKE_object_material_get(object, short(slot + 1));
    if (material == nullptr || material_is_edge_slot(*material) || material->nodetree == nullptr) {
      continue;
    }
    if (find_named_node(*material->nodetree, kPMXBaseTextureNodeName) != nullptr) {
      return true;
    }
  }
  return false;
}

Vector<Object *> collect_model_toon_meshes(Main *bmain, Object *active)
{
  Vector<Object *> meshes;
  Object *root = model_root_of(active);
  if (bmain == nullptr || root == nullptr) {
    return meshes;
  }
  for (Object &object : bmain->objects) {
    if (object.type != OB_MESH) {
      continue;
    }
    if (model_root_of(&object) != root) {
      continue;
    }
    if (!mesh_has_pmx_base_texture(&object)) {
      continue;
    }
    meshes.append(&object);
  }
  return meshes;
}

Vector<Material *> collect_model_toon_materials(const Span<Object *> meshes)
{
  Vector<Material *> materials;
  for (Object *object : meshes) {
    for (const int slot : IndexRange(object->totcol)) {
      Material *material = BKE_object_material_get(object, short(slot + 1));
      if (material == nullptr || material_is_edge_slot(*material)) {
        continue;
      }
      if (materials.contains(material)) {
        continue;
      }
      materials.append(material);
    }
  }
  return materials;
}

void apply_agx_high_contrast(Scene *scene)
{
  if (scene == nullptr) {
    return;
  }
  STRNCPY_UTF8(scene->view_settings.view_transform, kAgXViewTransform);
  STRNCPY_UTF8(scene->view_settings.look, kAgXHighContrastLook);
  DEG_id_tag_update(&scene->id, ID_RECALC_SHADING);
}

/* ----------------------------------------------------------------- */
/* Edge material.                                                    */
/* ----------------------------------------------------------------- */

void clear_node_tree(Main *bmain, bNodeTree &ntree)
{
  while (bNode *node = static_cast<bNode *>(ntree.nodes.first())) {
    bke::node_remove_node(bmain, ntree, *node, true);
  }
}

/**
 * Build the edge material's shader: one `MMDEdgePreview` group node driving the
 * Material Output. Mirrors mmd_tools' `__make_shader`.
 */
void build_edge_material_shader(Main *bmain,
                                Material &material,
                                bNodeTree *group,
                                const std::array<float, 4> &edge_color)
{
  bNodeTree *ntree = material.nodetree;
  if (ntree == nullptr || group == nullptr) {
    return;
  }
  clear_node_tree(bmain, *ntree);

  bNode *group_node = bke::node_add_node(nullptr, *ntree, "ShaderNodeGroup"_ustr);
  if (group_node == nullptr) {
    return;
  }
  STRNCPY_UTF8(group_node->name, kMMDEdgePreviewName);
  group_node->location[0] = 0.0f;
  group_node->location[1] = 0.0f;
  group_node->width = 200.0f;
  group_node->id = &group->id;
  id_us_plus(&group->id);

  bNode *output = add_shader_node(*ntree, SH_NODE_OUTPUT_MATERIAL, 420.0f, 0.0f);
  STRNCPY_UTF8(output->name, "Material Output");

  /* A group node's sockets are generated from the group interface, but only when
   * its declaration is rebuilt. Assigning `node->id` directly does not tag that,
   * so mirror what RNA does (`rna_NodeGroup_update`): tag the node property and
   * update the *node tree* ID, not the owning Material. Without this the group
   * node stays socket-less and the edge material has no surface shader. */
  BKE_ntree_update_tag_node_property(ntree, group_node);
  BKE_main_ensure_invariants(*bmain, ntree->id);

  bNodeSocket *shader_out = bke::node_find_enabled_output_socket(*group_node, "Shader");
  bNodeSocket *surface = bke::node_find_socket(*output, SOCK_IN, "Surface"_ustr);
  if (shader_out != nullptr && surface != nullptr) {
    bke::node_add_link(*ntree, *group_node, *shader_out, *output, *surface);
  }
  bke::node_set_active(*ntree, *output);

  if (bNodeSocket *color = bke::node_find_enabled_input_socket(*group_node, "Color")) {
    bNodeSocketValueRGBA *value = color->default_value_typed<bNodeSocketValueRGBA>();
    for (const int channel : IndexRange(4)) {
      value->value[channel] = edge_color[channel];
    }
  }
  if (bNodeSocket *alpha = bke::node_find_enabled_input_socket(*group_node, "Alpha")) {
    alpha->default_value_typed<bNodeSocketValueFloat>()->value = edge_color[3];
  }

  BKE_main_ensure_invariants(*bmain, ntree->id);
}

/** Create or update one `mmd_edge.*` material for a given edge color. */
Material *ensure_edge_material(Main *bmain,
                               const char *name,
                               const std::array<float, 4> &edge_color)
{
  bNodeTree *group = ensure_edge_preview_node_group(bmain);
  if (group == nullptr) {
    return nullptr;
  }

  Material *material = reinterpret_cast<Material *>(BKE_libblock_find_name(bmain, ID_MA, name));
  if (material == nullptr) {
    material = BKE_material_add(bmain, name);
  }
  if (material == nullptr) {
    return nullptr;
  }

  /* Keep the solid-mode viewport color meaningful; the rendered result comes
   * from the node group above. */
  material->r = edge_color[0];
  material->g = edge_color[1];
  material->b = edge_color[2];
  material->a = edge_color[3];

  /* mmd_tools: edges are single-sided (`is_double_sided = False`) and use the
   * dithered/hashed transparency path. MA_SURFACE_METHOD_DEFERRED is this DNA's
   * name for the "Dithered" render method. */
  material->blend_method = MA_BM_HASHED;
  material->surface_render_method = MA_SURFACE_METHOD_DEFERRED;
  material->blend_flag |= MA_BL_CULL_BACKFACE;

  build_edge_material_shader(bmain, *material, group, edge_color);
  return material;
}

/* ----------------------------------------------------------------- */
/* Per-mesh edge setup.                                              */
/* ----------------------------------------------------------------- */

bool material_name_is_edge(const Material *material)
{
  return material != nullptr && STRPREFIX(material->id.name + 2, kMMDEdgeMaterialPrefix);
}

/** Remove the Solidify modifier, preview vertex group, and `mmd_edge.*` slots. */
void clean_toon_edge(Main *bmain, Object *object)
{
  if (object == nullptr || object->type != OB_MESH) {
    return;
  }

  if (ModifierData *md = BKE_modifiers_findby_name(object, kMMDEdgePreviewName)) {
    BKE_modifier_remove_from_list(object, md);
    BKE_modifier_free(md);
  }

  if (bDeformGroup *group = BKE_object_defgroup_find_name(object, kMMDEdgePreviewName)) {
    BKE_object_defgroup_remove(object, group);
  }

  /* Edge slots are always appended after the originals, so walking backwards
   * removes exactly the generated slots and never touches PMX materials. Faces
   * only reference original indices, so no material-index remap is needed. */
  Mesh *mesh = reinterpret_cast<Mesh *>(object->data);
  if (mesh == nullptr) {
    return;
  }
  for (int slot = mesh->totcol - 1; slot >= 0; slot--) {
    if (!material_name_is_edge(mesh->mat[slot])) {
      continue;
    }
    BKE_id_material_pop(bmain, &mesh->id, slot);
  }
  BKE_object_material_active_index_sanitize(object);
}

/**
 * Fill the `mmd_edge_preview` vertex group.
 *
 * mmd_tools computes, per vertex, `mmd_edge_scale * material_edge_weight * 0.02`
 * where the material is taken from the *first* face using that vertex (its
 * reversed-polygon iteration leaves the lowest face index as the final write).
 */
void build_edge_preview_group(Object *object, const Span<float> material_edge_weights)
{
  Mesh *mesh = reinterpret_cast<Mesh *>(object->data);
  if (mesh == nullptr || mesh->verts_num == 0) {
    return;
  }

  /* Read the PMX per-vertex edge scale saved at import time. */
  Vector<float> edge_scale(mesh->verts_num, 1.0f);
  const int scale_group = BKE_object_defgroup_name_index(object, kPMXEdgeScaleGroup);
  if (scale_group >= 0) {
    const Span<MDeformVert> dverts = mesh->deform_verts();
    if (!dverts.is_empty()) {
      for (const int vi : IndexRange(mesh->verts_num)) {
        if (const MDeformWeight *dw = BKE_defvert_find_index(&dverts[vi], scale_group)) {
          edge_scale[vi] = dw->weight;
        }
        else {
          /* mmd_tools' `scale_map.get(i, 1.0)`: vertices outside the group
           * fall back to an unscaled edge. */
          edge_scale[vi] = 1.0f;
        }
      }
    }
  }

  /* Material of the first face using each vertex. */
  Vector<int> vert_material(mesh->verts_num, -1);
  const OffsetIndices<int> faces = mesh->faces();
  const Span<int> corner_verts = mesh->corner_verts();
  const bke::AttributeAccessor attributes = mesh->attributes();
  const VArray<int> material_indices = *attributes.lookup_or_default<int>(
      "material_index", bke::AttrDomain::Face, 0);
  for (const int face : faces.index_range()) {
    const int material_index = material_indices[face];
    for (const int vert : corner_verts.slice(faces[face])) {
      if (vert >= 0 && vert < mesh->verts_num && vert_material[vert] == -1) {
        vert_material[vert] = material_index;
      }
    }
  }

  if (bDeformGroup *existing = BKE_object_defgroup_find_name(object, kMMDEdgePreviewName)) {
    BKE_object_defgroup_remove(object, existing);
  }
  BKE_object_defgroup_new(object, kMMDEdgePreviewName);
  const int preview_group = BKE_object_defgroup_name_index(object, kMMDEdgePreviewName);
  if (preview_group < 0) {
    return;
  }

  MutableSpan<MDeformVert> dverts = mesh->deform_verts_for_write();
  if (dverts.is_empty()) {
    return;
  }
  for (const int vi : IndexRange(mesh->verts_num)) {
    const int material_index = vert_material[vi];
    const float edge_weight = (material_index >= 0 &&
                               material_index < int(material_edge_weights.size())) ?
                                  material_edge_weights[material_index] :
                                  1.0f;
    const float weight = std::clamp(
        edge_scale[vi] * edge_weight * kEdgeWeightScale, 0.0f, 1.0f);
    if (MDeformWeight *dw = BKE_defvert_ensure_index(&dverts[vi], preview_group)) {
      dw->weight = weight;
    }
  }
}

/** Append or update the `mmd_edge_preview` Solidify modifier. */
void ensure_edge_solidify_modifier(Object *object,
                                   const int material_offset,
                                   const float thickness)
{
  ModifierData *md = BKE_modifiers_findby_name(object, kMMDEdgePreviewName);
  if (md != nullptr && md->type != eModifierType_Solidify) {
    BKE_modifier_remove_from_list(object, md);
    BKE_modifier_free(md);
    md = nullptr;
  }
  if (md == nullptr) {
    md = BKE_modifier_new(eModifierType_Solidify);
    if (md == nullptr) {
      return;
    }
    /* mmd_tools adds the Solidify after the Armature modifier, which is what
     * `add_at_end` reproduces for an imported PMX mesh. */
    BKE_modifiers_add_at_end_if_possible(object, md);
    BKE_modifiers_persistent_uid_init(*object, *md);
    STRNCPY_UTF8(md->name, kMMDEdgePreviewName);
    BKE_modifier_unique_name(&object->modifiers, md);
  }

  SolidifyModifierData *smd = reinterpret_cast<SolidifyModifierData *>(md);
  smd->offset = thickness;                              /* RNA "thickness" */
  smd->offset_fac = 1.0f;                               /* RNA "offset" */
  smd->offset_fac_vg = kEdgeThicknessVertexGroupBase;   /* RNA "thickness_vertex_group" */
  smd->mat_ofs = short(material_offset);
  STRNCPY_UTF8(smd->defgrp_name, kMMDEdgePreviewName);
  /* Flip the shell inside-out and skip rim geometry, matching mmd_tools. */
  smd->flag = (smd->flag & ~MOD_SOLIDIFY_RIM) | MOD_SOLIDIFY_FLIP;
}

/**
 * Create the toon edge for one mesh.
 * \return Number of edge material slots appended (0 when nothing was created).
 */
int create_toon_edge(Main *bmain, Object *object, const float thickness)
{
  clean_toon_edge(bmain, object);

  Mesh *mesh = reinterpret_cast<Mesh *>(object->data);
  if (mesh == nullptr) {
    return 0;
  }
  const int material_offset = mesh->totcol;
  if (material_offset == 0) {
    return 0;
  }

  /* PMX edge size per original material index, used for the vertex group. */
  Vector<float> material_edge_weights(material_offset, 1.0f);
  Vector<Material *> edge_materials;
  edge_materials.reserve(material_offset);

  for (const int slot : IndexRange(material_offset)) {
    Material *material = mesh->mat[slot];
    bool enabled = false;
    std::array<float, 4> pmx_edge_color{0.0f, 0.0f, 0.0f, 0.0f};
    float edge_weight = 1.0f;
    const bool has_pmx_data = material != nullptr &&
                              read_pmx_material_edge_data(
                                  *material, enabled, pmx_edge_color, edge_weight);
    material_edge_weights[slot] = has_pmx_data ? edge_weight : 1.0f;

    if (material != nullptr && has_pmx_data && enabled) {
      char edge_name[MAX_ID_NAME - 2];
      SNPRINTF_UTF8(edge_name, "%s%s", kMMDEdgeMaterialPrefix, material->id.name + 2);
      edge_materials.append(ensure_edge_material(bmain, edge_name, kDefaultEdgeColor));
    }
    else if (material_offset > 1) {
      /* mmd_tools only pads with a fully transparent "disabled" material when
       * the mesh has more than one slot, so material_offset stays aligned. */
      char edge_name[MAX_ID_NAME - 2];
      SNPRINTF_UTF8(edge_name, "%sdisabled", kMMDEdgeMaterialPrefix);
      edge_materials.append(ensure_edge_material(bmain, edge_name, {0.0f, 0.0f, 0.0f, 0.0f}));
    }
  }

  if (edge_materials.is_empty()) {
    return 0;
  }
  for (Material *edge_material : edge_materials) {
    /* A null entry would still have to occupy a slot to keep material_offset
     * aligned with the original slots. */
    BKE_id_material_append(bmain, &mesh->id, edge_material);
  }

  build_edge_preview_group(object, material_edge_weights);
  ensure_edge_solidify_modifier(object, material_offset, thickness);

  DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
  return int(edge_materials.size());
}

/* ----------------------------------------------------------------- */
/* Operators.                                                        */
/* ----------------------------------------------------------------- */

enum class EdgePreviewAction : int {
  Create = 0,
  Clean = 1,
};

const EnumPropertyItem mmd_edge_preview_action_items[] = {
    {int(EdgePreviewAction::Create), "CREATE", 0, "Create", "Create the toon edge preview"},
    {int(EdgePreviewAction::Clean), "CLEAN", 0, "Clean", "Remove the toon edge preview"},
    {0, nullptr, 0, nullptr, nullptr},
};

enum class BasicToonAction : int {
  Create = 0,
  Clean = 1,
};

const EnumPropertyItem mmd_basic_toon_action_items[] = {
    {int(BasicToonAction::Create), "CREATE", 0, "Create", "Apply the basic toon shader"},
    {int(BasicToonAction::Clean), "CLEAN", 0, "Clean", "Remove the basic toon shader"},
    {0, nullptr, 0, nullptr, nullptr},
};

bool poll_mmd_model(bContext *C)
{
  Object *object = CTX_data_active_object(C);
  return object != nullptr && ELEM(object->type, OB_MESH, OB_EMPTY, OB_ARMATURE);
}

wmOperatorStatus mmd_edge_preview_setup_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Object *active = CTX_data_active_object(C);
  if (bmain == nullptr || active == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: select a PMX model first");
    return OPERATOR_CANCELLED;
  }

  const Vector<Object *> meshes = collect_model_meshes(bmain, active);
  if (meshes.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: no PMX mesh found for the active model");
    return OPERATOR_CANCELLED;
  }

  const EdgePreviewAction action = EdgePreviewAction(RNA_enum_get(op->ptr, "action"));
  if (action == EdgePreviewAction::Clean) {
    for (Object *object : meshes) {
      clean_toon_edge(bmain, object);
      DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
    }
    DEG_relations_tag_update(bmain);
    WM_event_add_notifier(C, NC_OBJECT | ND_MODIFIER, nullptr);
    WM_event_add_notifier(C, NC_MATERIAL | ND_SHADING, nullptr);
    BKE_reportf(op->reports,
                RPT_INFO,
                "MMD Render: cleared the toon edge on %d mesh(es)",
                int(meshes.size()));
    return OPERATOR_FINISHED;
  }

  float thickness = RNA_float_get(op->ptr, "thickness");
  if (!(thickness > 0.0f) || !std::isfinite(thickness)) {
    thickness = model_edge_thickness(model_root_of(active));
  }

  int created = 0;
  for (Object *object : meshes) {
    created += create_toon_edge(bmain, object, thickness);
  }
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_OBJECT | ND_MODIFIER, nullptr);
  WM_event_add_notifier(C, NC_MATERIAL | ND_SHADING, nullptr);

  if (created == 0) {
    BKE_report(op->reports,
               RPT_WARNING,
               "MMD Render: no material has the PMX toon-edge flag enabled");
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "MMD Render: created %d toon edge(s) on %d mesh(es), thickness %.4f",
              created,
              int(meshes.size()),
              thickness);
  return OPERATOR_FINISHED;
}

wmOperatorStatus mmd_basic_toon_setup_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Object *active = CTX_data_active_object(C);
  Scene *scene = CTX_data_scene(C);
  if (bmain == nullptr || active == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: select a PMX model first");
    return OPERATOR_CANCELLED;
  }

  const Vector<Object *> meshes = collect_model_toon_meshes(bmain, active);
  if (meshes.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: no PMX mesh found for the active model");
    return OPERATOR_CANCELLED;
  }

  const Vector<Material *> materials = collect_model_toon_materials(meshes);
  const BasicToonAction action = BasicToonAction(RNA_enum_get(op->ptr, "action"));
  if (action == BasicToonAction::Clean) {
    bNodeTree *group = nullptr;
    if (ID *existing = BKE_libblock_find_name(bmain, ID_NT, kBasicToonNodeGroup)) {
      group = reinterpret_cast<bNodeTree *>(existing);
    }
    int invalid = 0;
    int legacy_render_mode = 0;
    for (Material *material : materials) {
      const BasicToonCleanResult state = validate_basic_toon_clean(*material, group);
      if (state == BasicToonCleanResult::Failed) {
        invalid++;
      }
      else if (state == BasicToonCleanResult::LegacyRenderMode) {
        legacy_render_mode++;
      }
    }
    if (invalid > 0) {
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "MMD Render: could not restore the original Surface on %d material(s)",
                  invalid);
      return OPERATOR_CANCELLED;
    }
    int cleaned = 0;
    int failed = 0;
    for (Material *material : materials) {
      const BasicToonCleanResult result = clean_basic_toon_from_material(bmain, *material, group);
      if (result == BasicToonCleanResult::Cleaned ||
          result == BasicToonCleanResult::LegacyRenderMode)
      {
        cleaned++;
      }
      else if (result == BasicToonCleanResult::Failed) {
        failed++;
      }
    }
    WM_event_add_notifier(C, NC_MATERIAL | ND_SHADING, nullptr);
    if (failed > 0) {
      BKE_reportf(op->reports,
                  cleaned > 0 ? RPT_WARNING : RPT_ERROR,
                  "MMD Render: could not restore the original Surface on %d material(s)",
                  failed);
      if (cleaned == 0) {
        return OPERATOR_CANCELLED;
      }
    }
    if (legacy_render_mode > 0) {
      BKE_reportf(CTX_wm_reports(C),
                  RPT_WARNING,
                  "MMD Render: could not restore the original render mode on %d material(s); "
                  "keeping current render mode",
                  legacy_render_mode);
    }
    BKE_reportf(op->reports,
                RPT_INFO,
                "MMD Render: removed basic toon from %d material(s)",
                cleaned);
    return OPERATOR_FINISHED;
  }

  bNodeTree *existing_group = nullptr;
  if (ID *existing = BKE_libblock_find_name(bmain, ID_NT, kBasicToonNodeGroup)) {
    existing_group = reinterpret_cast<bNodeTree *>(existing);
    if (existing_group->nodes.first() == nullptr ||
        !basic_toon_group_has_required_interface(*existing_group))
    {
      BKE_report(op->reports, RPT_ERROR, "MMD Render: failed to build the basic toon node group");
      return OPERATOR_CANCELLED;
    }
  }
  int applicable = 0;
  int invalid = 0;
  for (Material *material : materials) {
    const BasicToonApplyPreflight state =
        preflight_basic_toon_apply(*material, existing_group);
    if (state == BasicToonApplyPreflight::Applicable) {
      applicable++;
    }
    else if (state == BasicToonApplyPreflight::Invalid) {
      invalid++;
    }
  }
  if (invalid > 0) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "MMD Render: invalid basic toon setup on %d material(s)",
                invalid);
    return OPERATOR_CANCELLED;
  }
  if (applicable == 0) {
    BKE_report(op->reports, RPT_WARNING, "MMD Render: no PMX material accepted the basic toon");
    return OPERATOR_CANCELLED;
  }
  bNodeTree *group = ensure_basic_toon_node_group(bmain);
  if (group == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: failed to build the basic toon node group");
    return OPERATOR_CANCELLED;
  }

  int applied = 0;
  for (Material *material : materials) {
    if (apply_basic_toon_to_material(bmain, *material, group)) {
      applied++;
    }
  }
  if (applied == 0) {
    BKE_report(op->reports, RPT_WARNING, "MMD Render: no PMX material accepted the basic toon");
    return OPERATOR_CANCELLED;
  }
  apply_agx_high_contrast(scene);
  WM_event_add_notifier(C, NC_MATERIAL | ND_SHADING, nullptr);
  WM_event_add_notifier(C, NC_SCENE | ND_RENDER_OPTIONS, nullptr);
  BKE_reportf(op->reports,
              RPT_INFO,
              "MMD Render: applied basic toon to %d material(s)",
              applied);
  return OPERATOR_FINISHED;
}

wmOperatorStatus mmd_toon_alpha_repair_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Object *active = CTX_data_active_object(C);
  if (bmain == nullptr || active == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: select a PMX model first");
    return OPERATOR_CANCELLED;
  }

  const Vector<Object *> meshes = collect_model_toon_meshes(bmain, active);
  if (meshes.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "MMD Render: no PMX mesh found for the active model");
    return OPERATOR_CANCELLED;
  }

  const Vector<Material *> materials = collect_model_toon_materials(meshes);
  bNodeTree *group = nullptr;
  if (ID *existing = BKE_libblock_find_name(bmain, ID_NT, kBasicToonNodeGroup)) {
    group = reinterpret_cast<bNodeTree *>(existing);
  }
  int invalid = 0;
  for (Material *material : materials) {
    if (!can_repair_toon_alpha_for_material(*material, group)) {
      invalid++;
    }
  }
  if (invalid > 0) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "MMD Render: invalid toon alpha node graph on %d material(s)",
                invalid);
    return OPERATOR_CANCELLED;
  }

  invalid = 0;
  int repaired = 0;
  int already_ok = 0;
  int no_alpha = 0;
  for (Material *material : materials) {
    const ToonAlphaRepairState state = repair_toon_alpha_for_material(bmain, *material, group);
    switch (state) {
      case ToonAlphaRepairState::Repaired:
        repaired++;
        break;
      case ToonAlphaRepairState::AlreadyOk:
        already_ok++;
        break;
      case ToonAlphaRepairState::NoAlphaSource:
        no_alpha++;
        break;
      case ToonAlphaRepairState::InvalidGraph:
        invalid++;
        break;
      case ToonAlphaRepairState::NotTooned:
        break;
    }
  }

  if (repaired == 0) {
    if (invalid > 0) {
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "MMD Render: invalid toon alpha node graph on %d material(s)",
                  invalid);
      return OPERATOR_CANCELLED;
    }
    if (already_ok == 0) {
      BKE_report(op->reports,
                 RPT_WARNING,
                 "MMD Render: no tooned material with a usable alpha source to repair");
      return OPERATOR_CANCELLED;
    }
    BKE_reportf(
        op->reports, RPT_INFO, "MMD Render: alpha already wired on %d material(s)", already_ok);
    return OPERATOR_FINISHED;
  }

  WM_event_add_notifier(C, NC_MATERIAL | ND_SHADING, nullptr);
  BKE_reportf(op->reports,
              RPT_INFO,
              "MMD Render: repaired alpha on %d material(s) (%d already ok, %d without alpha "
              "source, %d invalid)",
              repaired,
              already_ok,
              no_alpha,
              invalid);
  return OPERATOR_FINISHED;
}

/* ----------------------------------------------------------------- */
/* N-panel (sidebar) UI.                                             */
/* ----------------------------------------------------------------- */

bool mmd_render_panel_poll(const bContext *C, PanelType * /*pt*/)
{
  Object *object = CTX_data_active_object(C);
  return object != nullptr && ELEM(object->type, OB_MESH, OB_EMPTY, OB_ARMATURE);
}

void mmd_render_panel_draw(const bContext *C, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  Main *bmain = CTX_data_main(const_cast<bContext *>(C));
  Object *active = CTX_data_active_object(const_cast<bContext *>(C));
  Scene *scene = CTX_data_scene(const_cast<bContext *>(C));
  const MMDRenderPanelLanguage language = scene_mmd_render_panel_language(scene);
  const MMDRenderPanelText &text = mmd_render_panel_text(language);

  const char *language_name = mmd_render_panel_language_items[int(language)].name;
  layout.op_menu_enum(C,
                      "WM_OT_mmd_render_set_panel_language",
                      "language",
                      std::string(text.language) + ": " + language_name,
                      ICON_WORLD);
  layout.separator();

  const Vector<Object *> edge_meshes = collect_model_meshes(bmain, active);
  const Vector<Object *> toon_meshes = collect_model_toon_meshes(bmain, active);
  if (edge_meshes.is_empty() && toon_meshes.is_empty()) {
    if (object_imported_by_mmd_tools(model_root_of(active))) {
      ui::Layout &hint_column = layout.column(false);
      hint_column.red_alert_set(true);
      hint_column.label_multiline(text.mmd_tools_hint, ICON_ERROR);
      return;
    }
    layout.label(text.no_model, ICON_INFO);
    return;
  }

  int edge_capable = 0;
  for (Object *object : edge_meshes) {
    Mesh *mesh = reinterpret_cast<Mesh *>(object->data);
    if (mesh == nullptr) {
      continue;
    }
    for (const int slot : IndexRange(mesh->totcol)) {
      Material *material = mesh->mat[slot];
      bool enabled = false;
      std::array<float, 4> color{};
      float weight = 1.0f;
      if (material != nullptr && read_pmx_material_edge_data(*material, enabled, color, weight) &&
          enabled)
      {
        edge_capable++;
        break;
      }
    }
  }

  if (ui::Layout *edge = layout.panel(C, "mmd_render_toon_edge", false, text.toon_edge)) {
    char status[64];
    SNPRINTF(status, text.status_format, edge_capable, int(edge_meshes.size()));
    edge->label(status, ICON_MOD_SOLIDIFY);

    ui::Layout &column = edge->column(true);
    PointerRNA create_props = column.op(
        "WM_OT_mmd_edge_preview_setup", text.create_edge, ICON_MOD_SOLIDIFY);
    RNA_enum_set(&create_props, "action", int(EdgePreviewAction::Create));
    PointerRNA clean_props = column.op("WM_OT_mmd_edge_preview_setup", text.clean_edge, ICON_X);
    RNA_enum_set(&clean_props, "action", int(EdgePreviewAction::Clean));
  }

  const Vector<Material *> toon_materials = collect_model_toon_materials(toon_meshes);
  int toon_capable = 0;
  for (Material *material : toon_materials) {
    if (material->nodetree != nullptr &&
        find_named_node(*material->nodetree, kPMXBaseTextureNodeName) != nullptr)
    {
      toon_capable++;
    }
  }
  const int toon_repairable = count_toon_alpha_repairable(toon_materials);
  if (ui::Layout *toon = layout.panel(C, "mmd_render_basic_toon", false, text.basic_toon)) {
    char status[64];
    SNPRINTF(status, text.toon_status_format, toon_capable, int(toon_materials.size()));
    toon->label(status, ICON_NODETREE);
    SNPRINTF(status, text.repair_alpha_status_format, toon_repairable);
    toon->label(status, toon_repairable > 0 ? ICON_ERROR : ICON_CHECKMARK);

    ui::Layout &column = toon->column(true);
    PointerRNA create_props = column.op(
        "WM_OT_mmd_basic_toon_setup", text.create_toon, ICON_NODETREE);
    RNA_enum_set(&create_props, "action", int(BasicToonAction::Create));
    PointerRNA clean_props = column.op("WM_OT_mmd_basic_toon_setup", text.clean_toon, ICON_X);
    RNA_enum_set(&clean_props, "action", int(BasicToonAction::Clean));
    column.op("WM_OT_mmd_toon_alpha_repair", text.repair_alpha, ICON_FILE_REFRESH);
  }
}

}  // namespace

void WM_OT_mmd_render_set_panel_language(wmOperatorType *ot)
{
  ot->name = "Set MMD Render Panel Language";
  ot->description = "Set the display language used by the MMD Render panel";
  ot->idname = "WM_OT_mmd_render_set_panel_language";
  ot->exec = mmd_render_set_panel_language_exec;
  ot->poll = poll_mmd_model;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  ot->prop = RNA_def_enum(ot->srna,
                          "language",
                          mmd_render_panel_language_items,
                          int(MMDRenderPanelLanguage::Chinese),
                          "Language",
                          "MMD Render panel display language");
}

void WM_OT_mmd_edge_preview_setup(wmOperatorType *ot)
{
  ot->name = "MMD Toon Edge Preview";
  ot->description =
      "Preview PMX toon edge settings of the active model using a Solidify modifier";
  ot->idname = "WM_OT_mmd_edge_preview_setup";
  ot->exec = mmd_edge_preview_setup_exec;
  ot->poll = poll_mmd_model;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  ot->prop = RNA_def_enum(ot->srna,
                          "action",
                          mmd_edge_preview_action_items,
                          int(EdgePreviewAction::Create),
                          "Action",
                          "Create or remove the toon edge preview");
  RNA_def_float(ot->srna,
                "thickness",
                0.0f,
                0.0f,
                10.0f,
                "Thickness",
                "Solidify thickness for the edge shell; 0 derives it from the model root scale",
                0.0f,
                1.0f);
}

void WM_OT_mmd_basic_toon_setup(wmOperatorType *ot)
{
  ot->name = "MMD Basic Toon";
  ot->description =
      "Apply or remove the basic toon shader on the active PMX model; does not change toon edges";
  ot->idname = "WM_OT_mmd_basic_toon_setup";
  ot->exec = mmd_basic_toon_setup_exec;
  ot->poll = poll_mmd_model;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  ot->prop = RNA_def_enum(ot->srna,
                          "action",
                          mmd_basic_toon_action_items,
                          int(BasicToonAction::Create),
                          "Action",
                          "Apply or remove the basic toon shader");
}

void WM_OT_mmd_toon_alpha_repair(wmOperatorType *ot)
{
  ot->name = "MMD Toon Alpha Repair";
  ot->description = "Re-wire the toon color through an alpha mix on materials whose "
                    "transparency was dropped by the basic toon apply (black patches on "
                    "partially transparent textures, GitHub issue #9)";
  ot->idname = "WM_OT_mmd_toon_alpha_repair";
  ot->exec = mmd_toon_alpha_repair_exec;
  ot->poll = poll_mmd_model;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void ED_mmd_render_panel_register(ARegionType *art)
{
  if (art == nullptr) {
    return;
  }
  PanelType *pt = MEM_new_zeroed<PanelType>("spacetype view3d panel mmd render");
  STRNCPY_UTF8(pt->idname, "VIEW3D_PT_mmd_render");
  STRNCPY_UTF8(pt->label, N_("MMD Render"));
  /* Own sidebar tab, deliberately separate from the "MMD" physics tab. */
  STRNCPY_UTF8(pt->category, "MMD Render");
  STRNCPY_UTF8(pt->translation_context, BLT_I18NCONTEXT_DEFAULT_BPYRNA);
  pt->draw = mmd_render_panel_draw;
  pt->poll = mmd_render_panel_poll;
  BLI_addtail(&art->paneltypes, pt);
}

}  // namespace blender
