/* SPDX-FileCopyrightText: 2026 MuAnChen
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup io_pmx
 */

#include "IO_pmx.hh"
#include "importer/pmx_import.hh"

namespace blender {

PMXImportResult PMX_import(bContext *C, PMXImportParams &params, ReportList *error_reports)
{
  return io::pmx::importer_main(C, params, error_reports);
}

}  // namespace blender
