/*
 * This file is part of OpenATS COMPASS.
 *
 * COMPASS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * COMPASS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with COMPASS. If not, see <http://www.gnu.org/licenses/>.
 */

#include "report/reportexport.h"
#include "report/reportexporter.h"
#include "report/reportexporterjson.h"
#include "report/reportexporterlatex.h"

#include "itaskprovider.h"
#include "viewmanager.h"

#include "taskresult.h"

#include "appstate.h"
#include "system.h"
#include "files.h"
#include "logger.h"

#include <boost/filesystem.hpp>

#include <algorithm>

namespace ResultReport
{

/**
 * Notice: out of line, so there is one registry per process (also on Windows).
*/
ReportExport::exporterRegistryType& ReportExport::exporterRegistry()
{
    static exporterRegistryType registry;
    return registry;
}

/**
 */
// ReportExport::ReportExport(const std::string& class_name,
//                            const std::string& instance_name,
//                            TaskManager* task_manager)
// :   Configurable(class_name, instance_name, task_manager)
// {
//     registerParameter("author"           , &settings_.author           , ReportExportSettings().author           );
//     registerParameter("open_created_file", &settings_.open_created_file, ReportExportSettings().open_created_file);

//     registerParameter("latex_table_max_rows"     , &settings_.latex_table_max_rows     , ReportExportSettings().latex_table_max_rows     );
//     registerParameter("latex_table_max_col_width", &settings_.latex_table_max_col_width, ReportExportSettings().latex_table_max_col_width);
//     registerParameter("latex_table_min_cols_wide", &settings_.latex_table_min_cols_wide, ReportExportSettings().latex_table_min_cols_wide);
//     registerParameter("latex_pdf_max_reruns"     , &settings_.latex_pdf_max_reruns     , ReportExportSettings().latex_pdf_max_reruns     );

//     registerParameter("json_table_max_rows_inline", &settings_.json_table_max_rows_inline, ReportExportSettings().json_table_max_rows_inline);
//     registerParameter("json_table_max_cols_inline", &settings_.json_table_max_cols_inline, ReportExportSettings().json_table_max_cols_inline);

//     //fill in some default values if missing
//     if (!settings_.author.size())
//         settings_.author = Utils::System::getUserName();
//     if (!settings_.author.size())
//         settings_.author = "User";
// }

ReportExport::ReportExport(nlohmann::json& config, Configurable* parent, ITaskProvider& task_manager)
:   Configurable(config, parent), task_manager_(task_manager)
{
    registerParameter("author"           , &settings_.author           , ReportExportSettings().author           );
    registerParameter("open_created_file", &settings_.open_created_file, ReportExportSettings().open_created_file);

    registerParameter("latex_table_max_rows"     , &settings_.latex_table_max_rows     , ReportExportSettings().latex_table_max_rows     );
    registerParameter("latex_table_max_col_width", &settings_.latex_table_max_col_width, ReportExportSettings().latex_table_max_col_width);
    registerParameter("latex_table_min_cols_wide", &settings_.latex_table_min_cols_wide, ReportExportSettings().latex_table_min_cols_wide);
    registerParameter("latex_pdf_max_reruns"     , &settings_.latex_pdf_max_reruns     , ReportExportSettings().latex_pdf_max_reruns     );

    registerParameter("json_table_max_rows_inline", &settings_.json_table_max_rows_inline, ReportExportSettings().json_table_max_rows_inline);
    registerParameter("json_table_max_cols_inline", &settings_.json_table_max_cols_inline, ReportExportSettings().json_table_max_cols_inline);

    if (!settings_.author.size())
        settings_.author = Utils::System::getUserName();
    if (!settings_.author.size())
        settings_.author = "User";
}

/**
 */
ReportExport::~ReportExport()
{
}

/**
 */
std::string ReportExport::defaultExportDir(const TaskResult& result) const
{
    auto db_fn  = appState().lastDbFilename();
    auto db_dir = Utils::Files::getDirectoryFromPath(db_fn);

    auto report_dir = (boost::filesystem::path(db_dir) / boost::filesystem::path(Utils::Files::normalizeFilename(result.name(), false))).string();

    loginf << "db_fn " << db_fn << " db_dir " << db_dir
           << " result_name " << result.name() << " report_dir " << report_dir;

    return report_dir;
}

/**
 */
std::string ReportExport::defaultReportFilename(const TaskResult& result, ReportExportMode mode)
{
    return Utils::Files::normalizeFilename(result.name(), false) + reportExportMode2Extension(mode);
}

AppState& ReportExport::appState() const
{
    return task_manager_.appState();
}

/**
 */
LicenseManager& ReportExport::licenseManager() const
{
    return task_manager_.licenseManager();
}

/**
 */
ResultT<nlohmann::json> ReportExport::exportReport(TaskResult& result,
                                                   ReportExportMode mode,
                                                   const std::string& fn,
                                                   const std::string& resource_dir,
                                                   const std::string& section,
                                                   bool interaction_mode)
{
    created_file_.clear();
    logged_percent_ = 0;

    //create exporter
    auto exporter = createExporter(mode, fn, resource_dir, interaction_mode);
    if (!exporter)
        return Result::failed("Exporter could not be created for export type ''");

    auto exporter_ptr = exporter.get();

    connect(exporter.get(), &ReportExporter::progressChanged,
        [ this, exporter_ptr ] () { this->updateProgress(exporter_ptr); });

    // figure rendering triggers a load + view processing cycle per figure - suppress
    // the resulting progress dialogs for the export's duration (the modal export
    // dialog covers the busy state, and the popups steal OS focus)
    task_manager_.viewManager().setLoadDialogsSuppressed(true);

    //export using exporter
    auto res = exporter->exportReport(result, section);

    if (res.ok())
        created_file_ = exporter->createdFile();

    task_manager_.viewManager().setLoadDialogsSuppressed(false);

    return res;
}

/**
 */
std::unique_ptr<ReportExporter> ReportExport::createExporter(ReportExportMode mode,
                                                             const std::string& fn,
                                                             const std::string& resource_dir,
                                                             bool interaction_mode) const
{
    if (mode == ReportExportMode::JSONFile)
    {
        return std::unique_ptr<ReportExporter>(new ReportExporterJSONFile(this, fn, resource_dir, interaction_mode));
    }
    else if (mode == ReportExportMode::JSONBlob)
    {
        return std::unique_ptr<ReportExporter>(new ReportExporterJSONBlob(this, fn, resource_dir, interaction_mode));
    }
    else if (mode == ReportExportMode::Latex)
    {
        return std::unique_ptr<ReportExporter>(new ReportExporterLatexFiles(this, fn, resource_dir, interaction_mode));
    }
    else if (mode == ReportExportMode::LatexPDF)
    {
        return std::unique_ptr<ReportExporter>(new ReportExporterLatexPDF(this, fn, resource_dir, interaction_mode));
    }

    // modes added by plugins (e.g. DocX), none registered => the caller fails with "exporter could not be created"
    if (exporterRegistry().has(mode))
        return exporterRegistry().creator(mode)(this, fn, resource_dir, interaction_mode);

    return std::unique_ptr<ReportExporter>();
}

/**
 */
void ReportExport::updateProgress(ReportExporter* exporter)
{
    traced_assert(exporter);

    //loginf << "num exported: " << exporter->numSectionsExported() << ", num total: " << exporter->numSectionsTotal();

    status_   = exporter->status();
    progress_ = exporter->progress();

    // coarse progress in the log, in steps of 10 percent
    const int percent = std::min(100, std::max(0, (int)(100.0 * progress_)));
    if (percent >= logged_percent_ + 10)
    {
        logged_percent_ = percent - percent % 10;
        loginf << "report export " << logged_percent_ << "%: " << status_;
    }

    emit progressChanged();
}

}

