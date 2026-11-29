/* SPDX-FileCopyrightText: 2026 SekaiBlender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup io_pmx
 */

#include "testing/testing.h"

#include "BKE_anim_data.hh"
#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_global.hh"
#include "BKE_gtest_base.hh"
#include "BKE_idprop.hh"
#include "BKE_idtype.hh"
#include "BKE_key.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_scene.hh"
#include "BKE_wm_runtime.hh"

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_path_utils.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"
#include "BLI_tempfile.hh"

#include "DNA_anim_types.h"
#include "DNA_collection_types.h"
#include "DNA_key_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_windowmanager_types.h"

#include "MEM_guardedalloc.h"

#include "intern/pmx_writer.h"
#include "pmx_import.hh"
#include "pmx_import_mesh.hh"
#include "pmx_import_morph.hh"
#include "pmx_import_morph_controller.hh"

#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace blender::io::pmx::tests {
namespace {

class PMXImportMorph : public bke::BlenderGTestBase {};

static PMXModel make_vertex_morph_model(const std::vector<std::array<float, 3>> &offsets,
                                        const float base_y = 0.0f)
{
  PMXModel model;
  PMXVertex vertex{};
  vertex.pos[1] = base_y;
  model.vertices.push_back(vertex);
  PMXMorph morph{};
  morph.type = MorphType::Vertex;
  morph.name_local = "Vertex";
  for (const std::array<float, 3> &offset : offsets) {
    morph.vertex_offsets.push_back({0, {offset[0], offset[1], offset[2]}});
  }
  model.morphs.push_back(morph);
  return model;
}

static int driver_count(const Key *key)
{
  const AnimData *adt = BKE_animdata_from_id(const_cast<ID *>(&key->id));
  return adt ? BLI_listbase_count(&adt->drivers) : 0;
}

static void expect_driver_count(const Key *key, const int expected)
{
  const AnimData *adt = BKE_animdata_from_id(const_cast<ID *>(&key->id));
  if (expected > 0) {
    EXPECT_NE(adt, nullptr);
  }
  EXPECT_EQ(adt ? BLI_listbase_count(&adt->drivers) : 0, expected);
}

static void init_minimal_controller_context(PMXImportContext &ctx,
                                            Main *bmain,
                                            ReportList *reports)
{
  ctx.bmain = bmain;
  ctx.reports = reports;
  ctx.root_obj = BKE_object_add_only_object(bmain, OB_EMPTY, "Root");
  ctx.morph_names.append("Vertex Morph");
  ctx.morph_indices.append(0);
  ctx.group_morph_report.valid = true;
  ctx.group_morph_report.morph_count = 1;
  ctx.group_morph_report.supported_channel_count = 1;
  PMXMorphChannel channel;
  channel.morph_index = 0;
  channel.source_name = "Vertex Morph";
  channel.blender_name = "Vertex Morph";
  channel.type = MorphType::Vertex;
  channel.controller_channel = true;
  channel.vertex_output = true;
  ctx.group_morph_report.channels.push_back(channel);
}

static Object *add_controller_destination(PMXImportContext &ctx, const char *name)
{
  Object *obj = BKE_object_add_only_object(ctx.bmain, OB_MESH, name);
  Mesh *mesh = BKE_mesh_add(ctx.bmain, name);
  obj->data = &mesh->id;
  Key *key = BKE_key_add(ctx.bmain, &mesh->id);
  mesh->key = key;
  key->type = KEY_RELATIVE;
  (void)BKE_keyblock_add(key, "Vertex Morph");
  ctx.mesh_objects.append(obj);
  return obj;
}

static void enable_controller_expression(PMXImportContext &ctx)
{
  PMXMorphChannel group_channel;
  group_channel.morph_index = 1;
  group_channel.source_name = "Group";
  group_channel.blender_name = "Group 1";
  group_channel.type = MorphType::Group;
  group_channel.controller_channel = true;
  ctx.group_morph_report.channels.push_back(group_channel);
  ctx.group_morph_report.supported_channel_count = 2;

  ctx.group_morph_expression_report.valid = true;
  PMXVertexMorphExpression expression;
  expression.vertex_morph_index = 0;
  expression.vertex_morph_name = "Vertex Morph";
  expression.raw_morph_indices = {0, 1};
  expression.coefficients = {1.0f, 1.0f};
  ctx.group_morph_expression_report.vertex_expressions.push_back(expression);
}

static Key *destination_key(const Object *obj)
{
  return reinterpret_cast<const Mesh *>(obj->data)->key;
}

static Object *find_object_by_name(Main *bmain, const char *name, const ObjectType type)
{
  for (Object &obj : bmain->objects) {
    if (obj.type == type && STREQ(obj.id.name + 2, name)) {
      return &obj;
    }
  }
  return nullptr;
}

static Collection *find_collection_by_name(Main *bmain, const char *name)
{
  for (Collection &collection : bmain->collections) {
    if (STREQ(collection.id.name + 2, name)) {
      return &collection;
    }
  }
  return nullptr;
}

static Object *find_mesh_with_keyblock(Main *bmain, const char *keyblock_name)
{
  for (Object &obj : bmain->objects) {
    if (obj.type != OB_MESH) {
      continue;
    }
    Mesh *mesh = reinterpret_cast<Mesh *>(obj.data);
    if (mesh->key != nullptr && BKE_keyblock_find_name(mesh->key, keyblock_name) != nullptr) {
      return &obj;
    }
  }
  return nullptr;
}

static PMXModel make_importer_test_model()
{
  PMXModel model;
  model.header.encoding = uint8_t(PMXEncoding::UTF8);
  model.name_local = "ImporterTest";
  model.name_universal = "ImporterTest";
  model.comment_local = "Controller failure regression";
  model.comment_universal = "Controller failure regression";

  for (int index = 0; index < 3; index++) {
    PMXVertex vertex{};
    vertex.pos[0] = float(index == 1);
    vertex.pos[1] = float(index == 2);
    vertex.normal[2] = 1.0f;
    vertex.weight_type = BoneWeightType::BDEF1;
    vertex.bone_indices = {0};
    vertex.bone_weights = {1.0f};
    model.vertices.push_back(vertex);
  }
  model.face_indices = {0, 1, 2};

  PMXMaterial material{};
  material.name_local = "Material";
  material.diffuse[0] = 1.0f;
  material.diffuse[1] = 1.0f;
  material.diffuse[2] = 1.0f;
  material.diffuse[3] = 1.0f;
  material.specular_power = 1.0f;
  material.edge_color[3] = 1.0f;
  material.texture_idx = -1;
  material.sphere_texture_idx = -1;
  material.sphere_mode = SphereMode::None;
  material.toon_flag = 0;
  material.toon_texture_idx = -1;
  material.face_vertex_count = 3;
  model.materials.push_back(material);

  PMXBone bone{};
  bone.name_local = "Root";
  bone.parent_index = -1;
  bone.tail_pos_bone = -2;
  bone.tail_pos_offset[2] = 1.0f;
  bone.flag = BONE_FLAG_ROTATABLE | BONE_FLAG_VISIBLE | BONE_FLAG_ENABLED;
  bone.inherit_parent_index = -1;
  bone.ik_target_index = -1;
  bone.external_parent_index = -1;
  model.bones.push_back(bone);

  PMXMorph morph{};
  morph.name_local = "Vertex Morph";
  morph.name_universal = "Vertex Morph";
  morph.type = MorphType::Vertex;
  morph.vertex_offsets.push_back({0, {0.0f, 1.0f, 0.0f}});
  model.morphs.push_back(morph);
  return model;
}

static std::string write_importer_test_pmx()
{
  char temp_dir[FILE_MAX];
  BLI_temp_directory_path_get(temp_dir, sizeof(temp_dir));
  const std::string filepath = std::string(temp_dir) + "pmx_importer_controller_failure.pmx";
  PMXWriter::write(make_importer_test_model(), filepath);
  return filepath;
}

class PMXImporterTestData {
 public:
  Main *bmain = nullptr;
  bContext *C = nullptr;
  Scene *scene = nullptr;
  ViewLayer *view_layer = nullptr;
  Object *first = nullptr;
  Object *second = nullptr;

  PMXImporterTestData()
  {
    this->bmain = BKE_main_new();
    G.main = this->bmain;
    wmWindowManager *wm = BKE_id_new<wmWindowManager>(this->bmain, "WMdummy");
    wm->runtime = MEM_new<bke::WindowManagerRuntime>(__func__);
    this->C = CTX_create();
    CTX_data_main_set(this->C, this->bmain);
    CTX_wm_manager_set(this->C, wm);
    this->scene = BKE_scene_add(this->bmain, "Scene");
    CTX_data_scene_set(this->C, this->scene);
    this->view_layer = this->scene->view_layers.first();

    this->first = BKE_object_add_only_object(this->bmain, OB_EMPTY, "First");
    this->second = BKE_object_add_only_object(this->bmain, OB_EMPTY, "Second");
    BKE_collection_object_add(this->bmain, this->scene->master_collection, this->first);
    BKE_collection_object_add(this->bmain, this->scene->master_collection, this->second);
    BKE_view_layer_synced_ensure(*this->bmain, this->scene, this->view_layer);
    BKE_view_layer_base_deselect_all(*this->bmain, this->scene, this->view_layer);
    Base *first_base = BKE_view_layer_base_find(this->view_layer, this->first);
    Base *second_base = BKE_view_layer_base_find(this->view_layer, this->second);
    first_base->flag |= BASE_SELECTED | BASE_SELECTABLE;
    second_base->flag |= BASE_SELECTED | BASE_SELECTABLE;
    this->view_layer->basact = second_base;
  }

  ~PMXImporterTestData()
  {
    CTX_free(this->C);
    BKE_main_free(this->bmain);
    G.main = nullptr;
  }
};

TEST_F(PMXImportMorph, AcceptsLargeFiniteOffset)
{
  const PMXModel model = make_vertex_morph_model({{0.0f, 1001.0f, 0.0f}});
  EXPECT_NO_THROW(validate_pmx_vertex_morph_offsets(model, 0.08f));
}

TEST_F(PMXImportMorph, RejectsNonFiniteOffsetWithoutMesh)
{
  PMXModel model;
  PMXMorph morph{};
  morph.type = MorphType::Vertex;
  morph.vertex_offsets.push_back(
      {0, {0.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f}});
  model.morphs.push_back(morph);
  EXPECT_THROW(validate_pmx_vertex_morph_offsets(model, 0.08f), std::runtime_error);
}

TEST_F(PMXImportMorph, AcceptsFloatBoundaryWithoutOverflow)
{
  const PMXModel model = make_vertex_morph_model({{0.0f, 4.0e37f, 0.0f}}, 3.0e38f);
  EXPECT_NO_THROW(validate_pmx_vertex_morph_offsets(model, 1.0f));
}

TEST_F(PMXImportMorph, RejectsFloatBoundaryOverflow)
{
  const PMXModel model = make_vertex_morph_model({{0.0f, 5.0e37f, 0.0f}}, 3.0e38f);
  EXPECT_THROW(validate_pmx_vertex_morph_offsets(model, 1.0f), std::runtime_error);
}

TEST_F(PMXImportMorph, RejectsAccumulatedFloatOverflow)
{
  const PMXModel model = make_vertex_morph_model(
      std::vector<std::array<float, 3>>(15, {0.0f, 3.0e38f, 0.0f}));
  EXPECT_THROW(validate_pmx_vertex_morph_offsets(model, 0.08f), std::runtime_error);
}

TEST_F(PMXImportMorph, ControllerPersistenceFailureReturnsFalse)
{
  Main *bmain = BKE_main_new();
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  PMXImportContext ctx{};
  init_minimal_controller_context(ctx, bmain, &reports);

  EXPECT_FALSE(create_morph_controller(ctx));
  BKE_reports_free(&reports);
  BKE_main_free(bmain);
}

TEST_F(PMXImportMorph, ControllerPersistsDefinitionWithModelCollection)
{
  Main *bmain = BKE_main_new();
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  PMXImportContext ctx{};
  init_minimal_controller_context(ctx, bmain, &reports);
  ctx.model_collection = BKE_collection_add(bmain, nullptr, "Model");

  ASSERT_TRUE(create_morph_controller(ctx));
  ASSERT_NE(ctx.morph_controller_obj, nullptr);
  IDProperty *properties = IDP_ID_system_properties_get(&ctx.morph_controller_obj->id);
  IDProperty *definition = IDP_GetPropertyFromGroup_null(properties,
                                                         "mmd_pmx_morph_definition");
  ASSERT_NE(definition, nullptr);
  IDProperty *valid = IDP_GetPropertyFromGroup_null(definition, "valid");
  ASSERT_NE(valid, nullptr);
  EXPECT_TRUE(IDP_bool_get(valid));

  BKE_reports_free(&reports);
  BKE_main_free(bmain);
}

TEST_F(PMXImportMorph, ControllerFailurePropagatesAsImporterException)
{
  Main *bmain = BKE_main_new();
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  PMXImportContext ctx{};
  init_minimal_controller_context(ctx, bmain, &reports);

  EXPECT_THROW(create_morph_controller_or_throw(ctx), std::runtime_error);
  BKE_reports_free(&reports);
  BKE_main_free(bmain);
}

TEST_F(PMXImportMorph, ControllerExpressionDriverFailureRollsBackBatch)
{
  Main *bmain = BKE_main_new();
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  PMXImportContext ctx{};
  init_minimal_controller_context(ctx, bmain, &reports);
  enable_controller_expression(ctx);
  Object *first = add_controller_destination(ctx, "First");
  Object *second = add_controller_destination(ctx, "Second");

  MorphControllerDriverHooks hooks;
  int expression_calls = 0;
  Key *first_dst_key = nullptr;
  hooks.expression_creator = [&](const GeometryDriverPlan &plan,
                                 Object *controller_obj,
                                 std::vector<CreatedDriver> &created) {
    if (++expression_calls == 2) {
      expect_driver_count(first_dst_key, 1);
      expect_driver_count(plan.dst_key, 0);
      return false;
    }
    const bool success = add_expression_morph_driver(plan, controller_obj, created);
    if (success) {
      first_dst_key = plan.dst_key;
      expect_driver_count(first_dst_key, 1);
    }
    return success;
  };

  EXPECT_FALSE(create_morph_controller(ctx, hooks));
  EXPECT_EQ(expression_calls, 2);
  EXPECT_EQ(driver_count(destination_key(first)), 0);
  EXPECT_EQ(driver_count(destination_key(second)), 0);
  BKE_reports_free(&reports);
  BKE_main_free(bmain);
}

TEST_F(PMXImportMorph, ControllerDirectDriverFailureRollsBackBatch)
{
  Main *bmain = BKE_main_new();
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  PMXImportContext ctx{};
  init_minimal_controller_context(ctx, bmain, &reports);
  Object *first = add_controller_destination(ctx, "First");
  Object *second = add_controller_destination(ctx, "Second");

  MorphControllerDriverHooks hooks;
  int direct_calls = 0;
  Key *first_dst_key = nullptr;
  hooks.direct_creator = [&](Key *dst_key,
                             KeyBlock *dst_key_block,
                             Object *controller_obj,
                             Key *controller_key,
                             KeyBlock *controller_key_block,
                             CreatedDriver *created) {
    if (++direct_calls == 2) {
      expect_driver_count(first_dst_key, 1);
      expect_driver_count(dst_key, 0);
      return false;
    }
    const bool success = add_direct_morph_driver(dst_key,
                                                 dst_key_block,
                                                 controller_obj,
                                                 controller_key,
                                                 controller_key_block,
                                                 created);
    if (success) {
      first_dst_key = dst_key;
      expect_driver_count(first_dst_key, 1);
    }
    return success;
  };

  EXPECT_FALSE(create_morph_controller(ctx, hooks));
  EXPECT_EQ(direct_calls, 2);
  EXPECT_EQ(driver_count(destination_key(first)), 0);
  EXPECT_EQ(driver_count(destination_key(second)), 0);
  BKE_reports_free(&reports);
  BKE_main_free(bmain);
}

TEST_F(PMXImportMorph, ImporterControllerFailureRollsBackSceneChanges)
{
  PMXImporterTestData data;
  const std::string filepath = write_importer_test_pmx();
  PMXImportParams params{};
  STRNCPY(params.filepath, filepath.c_str());
  ReportList error_reports;
  BKE_reports_init(&error_reports, RPT_STORE);
  Set<const ID *> *ids_before_import = BKE_main_set_create(data.bmain, nullptr);
  const size_t id_count_before_import = ids_before_import->size();

  bool controller_hook_called = false;
  PMXImportHooks hooks;
  hooks.create_morph_controller = [&](PMXImportContext &ctx) {
    controller_hook_called = true;
    MorphControllerDriverHooks driver_hooks;
    driver_hooks.direct_creator = [](Key *,
                                     KeyBlock *,
                                     Object *,
                                     Key *,
                                     KeyBlock *,
                                     CreatedDriver *) { return false; };
    create_morph_controller_or_throw(ctx, driver_hooks);
  };

  const PMXImportResult result = importer_main(data.C, params, &error_reports, hooks);
  EXPECT_TRUE(controller_hook_called);
  EXPECT_EQ(result, PMXImportResult::FailedAfterSceneChanges);

  bool found_controller_error = false;
  for (const Report &report : error_reports.list) {
    if (report.type == RPT_ERROR &&
        std::strstr(report.message, "PMX morph controller creation failed") != nullptr)
    {
      found_controller_error = true;
    }
  }
  EXPECT_TRUE(found_controller_error);

  Set<const ID *> *ids_after_import = BKE_main_set_create(data.bmain, nullptr);
  EXPECT_EQ(ids_after_import->size(), id_count_before_import);
  for (const ID *id : *ids_before_import) {
    EXPECT_TRUE(ids_after_import->contains(id));
  }
  EXPECT_EQ(BKE_view_layer_active_object_get(data.view_layer), data.second);
  int selected_count = 0;
  for (Base &base : *BKE_view_layer_object_bases_get(data.view_layer)) {
    if ((base.flag & BASE_SELECTED) != 0) {
      selected_count++;
      EXPECT_TRUE(base.object == data.first || base.object == data.second);
    }
  }
  EXPECT_EQ(selected_count, 2);

  MEM_delete(ids_after_import);
  MEM_delete(ids_before_import);
  BKE_reports_free(&error_reports);
  BLI_delete(filepath.c_str(), false, false);
}

TEST_F(PMXImportMorph, ImporterDefaultHooksSucceedAndWireController)
{
  PMXImporterTestData data;
  const std::string filepath = write_importer_test_pmx();
  PMXImportParams params{};
  STRNCPY(params.filepath, filepath.c_str());
  params.split_by_material = false;
  ReportList error_reports;
  BKE_reports_init(&error_reports, RPT_STORE);

  EXPECT_EQ(importer_main(data.C, params, &error_reports),
            PMXImportResult::Succeeded);
  EXPECT_TRUE(error_reports.list.is_empty());

  Object *root = find_object_by_name(data.bmain, "ImporterTest", OB_EMPTY);
  Object *mesh_obj = find_mesh_with_keyblock(data.bmain, "Vertex Morph");
  Object *controller = find_object_by_name(data.bmain, "PMXMorphController", OB_MESH);
  Collection *model_collection = find_collection_by_name(data.bmain, "ImporterTest");
  Collection *controls_collection = find_collection_by_name(data.bmain, "PMX Controls");
  ASSERT_NE(root, nullptr);
  ASSERT_NE(mesh_obj, nullptr);
  ASSERT_NE(controller, nullptr);
  ASSERT_NE(model_collection, nullptr);
  ASSERT_NE(controls_collection, nullptr);
  EXPECT_TRUE(BKE_collection_has_object(model_collection, root));
  EXPECT_TRUE(BKE_collection_has_object(controls_collection, controller));
  EXPECT_EQ(controller->parent, root);

  IDProperty *collection_properties = IDP_ID_system_properties_get(&model_collection->id);
  IDProperty *collection_definition = IDP_GetPropertyFromGroup_null(
      collection_properties, "mmd_pmx_morph_definition");
  IDProperty *controller_properties = IDP_ID_system_properties_get(&controller->id);
  IDProperty *controller_definition = IDP_GetPropertyFromGroup_null(
      controller_properties, "mmd_pmx_morph_definition");
  ASSERT_NE(collection_definition, nullptr);
  ASSERT_NE(controller_definition, nullptr);
  IDProperty *collection_valid = IDP_GetPropertyFromGroup_null(collection_definition, "valid");
  IDProperty *controller_valid = IDP_GetPropertyFromGroup_null(controller_definition, "valid");
  ASSERT_NE(collection_valid, nullptr);
  ASSERT_NE(controller_valid, nullptr);
  EXPECT_TRUE(IDP_bool_get(collection_valid));
  EXPECT_TRUE(IDP_bool_get(controller_valid));

  Mesh *mesh = reinterpret_cast<Mesh *>(mesh_obj->data);
  ASSERT_NE(mesh->key, nullptr);
  EXPECT_EQ(driver_count(mesh->key), 1);
  AnimData *adt = BKE_animdata_from_id(&mesh->key->id);
  ASSERT_NE(adt, nullptr);
  ASSERT_FALSE(adt->drivers.is_empty());
  FCurve *fcurve = adt->drivers.first();
  ASSERT_NE(fcurve, nullptr);
  ASSERT_NE(fcurve->driver, nullptr);
  ASSERT_FALSE(fcurve->driver->variables.is_empty());
  DriverVar *variable = fcurve->driver->variables.first();
  ASSERT_NE(variable, nullptr);
  EXPECT_EQ(variable->targets[0].id, &controller->id);
  ASSERT_NE(variable->targets[0].rna_path, nullptr);
  EXPECT_STREQ(variable->targets[0].rna_path,
               "data.shape_keys.key_blocks[\"Vertex Morph\"].value");

  EXPECT_EQ(BKE_view_layer_active_object_get(data.view_layer), root);
  int selected_count = 0;
  for (Base &base : *BKE_view_layer_object_bases_get(data.view_layer)) {
    if ((base.flag & BASE_SELECTED) != 0) {
      selected_count++;
      EXPECT_EQ(base.object, root);
    }
  }
  EXPECT_EQ(selected_count, 1);

  BKE_reports_free(&error_reports);
  BLI_delete(filepath.c_str(), false, false);
}

TEST_F(PMXImportMorph, ImporterRollbackRemovesNewIds)
{
  Main *bmain = BKE_main_new();
  Object *existing_object = BKE_object_add_only_object(bmain, OB_EMPTY, "Existing");
  Set<const ID *> *ids_before_import = BKE_main_set_create(bmain, nullptr);
  const size_t id_count_before_import = ids_before_import->size();

  Object *transient_object = BKE_object_add_only_object(bmain, OB_MESH, "Transient");
  Mesh *transient_mesh = BKE_mesh_add(bmain, "TransientMesh");
  transient_object->data = &transient_mesh->id;
  Key *transient_key = BKE_key_add(bmain, &transient_mesh->id);
  transient_mesh->key = transient_key;
  transient_key->type = KEY_RELATIVE;
  (void)BKE_keyblock_add(transient_key, "Basis");

  Set<const ID *> *ids_during_import = BKE_main_set_create(bmain, nullptr);
  EXPECT_GT(ids_during_import->size(), id_count_before_import);
  MEM_delete(ids_during_import);

  rollback_pmx_import_ids(bmain, *ids_before_import);

  Set<const ID *> *ids_after_import = BKE_main_set_create(bmain, nullptr);
  EXPECT_EQ(ids_after_import->size(), id_count_before_import);
  for (const ID *id : *ids_before_import) {
    EXPECT_TRUE(ids_after_import->contains(id));
  }
  EXPECT_TRUE(ids_after_import->contains(&existing_object->id));

  MEM_delete(ids_after_import);
  MEM_delete(ids_before_import);
  BKE_main_free(bmain);
}

}  // namespace
}  // namespace blender::io::pmx::tests
