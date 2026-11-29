/* SPDX-FileCopyrightText: 2026 MuAnChen
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup io_pmx
 */

#pragma once

#include "IO_pmx.hh"

#include "BLI_set.hh"

#include <functional>
#include <vector>

struct Main;
struct Scene;
struct ViewLayer;
struct Object;
struct ID;

namespace blender::io::pmx {

struct PMXImportContext;

struct PMXImportHooks {
  std::function<void(PMXImportContext &)> create_morph_controller;
};

struct PMXImportViewLayerState {
  Object *active_object = nullptr;
  std::vector<Object *> selected_objects;
};

PMXImportViewLayerState capture_pmx_import_view_layer_state(ViewLayer *view_layer);
void rollback_pmx_import_ids(Main *bmain, const Set<const ID *> &ids_before_import);
void rollback_pmx_import(Main *bmain,
                         Scene *scene,
                         ViewLayer *view_layer,
                         const Set<const ID *> &ids_before_import,
                         const PMXImportViewLayerState &view_layer_state);

PMXImportResult importer_main(bContext *C,
                              PMXImportParams &params,
                              ReportList *error_reports,
                              const PMXImportHooks &hooks = {});

}  // namespace blender::io::pmx
