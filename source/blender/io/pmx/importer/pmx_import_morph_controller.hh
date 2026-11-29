/* SPDX-FileCopyrightText: 2026 MuAnChen
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup io_pmx
 */

#pragma once

#include <functional>
#include <string>
#include <vector>

struct Object;
struct Key;
struct KeyBlock;
struct FCurve;

namespace blender::io::pmx {

struct PMXImportContext;

struct DriverTerm {
  std::string variable_name;
  std::string source_path;
  float coefficient = 0.0f;
};

struct GeometryDriverPlan {
  Key *dst_key = nullptr;
  KeyBlock *dst_key_block = nullptr;
  std::string dst_path;
  std::vector<DriverTerm> terms;
  std::string expression;
};

struct CreatedDriver {
  Key *key = nullptr;
  FCurve *fcurve = nullptr;
};

using ExpressionDriverCreator =
    std::function<bool(const GeometryDriverPlan &, Object *, std::vector<CreatedDriver> &)>;
using DirectDriverCreator = std::function<bool(Key *,
                                               KeyBlock *,
                                               Object *,
                                               Key *,
                                               KeyBlock *,
                                               CreatedDriver *)>;

bool add_expression_morph_driver(const GeometryDriverPlan &plan,
                                 Object *controller_obj,
                                 std::vector<CreatedDriver> &created);
bool add_direct_morph_driver(Key *dst_key,
                             KeyBlock *dst_key_block,
                             Object *controller_obj,
                             Key *controller_key,
                             KeyBlock *controller_key_block,
                             CreatedDriver *r_created = nullptr);
bool create_expression_driver_batch(const std::vector<GeometryDriverPlan> &plans,
                                    Object *controller_obj,
                                    const ExpressionDriverCreator &create_driver,
                                    std::vector<CreatedDriver> &created);
void rollback_created_morph_drivers(std::vector<CreatedDriver> &created);

struct MorphControllerDriverHooks {
  ExpressionDriverCreator expression_creator = add_expression_morph_driver;
  DirectDriverCreator direct_creator = add_direct_morph_driver;
};

/** Create the shared vertex morph control mesh and connect mesh shape keys to it. */
bool create_morph_controller(PMXImportContext &ctx);
bool create_morph_controller(PMXImportContext &ctx,
                             const MorphControllerDriverHooks &hooks);
void create_morph_controller_or_throw(PMXImportContext &ctx);
void create_morph_controller_or_throw(PMXImportContext &ctx,
                                      const MorphControllerDriverHooks &hooks);

}  // namespace blender::io::pmx
