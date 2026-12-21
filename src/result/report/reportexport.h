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

#pragma once

#include "compass_result_export.h"

#include "reportdefs.h"
#include "configurable.h"

#include "creatorregistry.h"
#include "result.h"

#include <functional>
#include <map>
#include <string>
#include <memory>

#include <QObject>

class AppState;
class LicenseManager;
class TaskResult;
class ITaskProvider;

namespace ResultReport
{

class Section;
class SectionContent;

class ReportExporter;

/**
 */
class COMPASS_RESULT_API ReportExport : public QObject, public Configurable
{
    Q_OBJECT
public:
    typedef std::function<std::unique_ptr<ReportExporter>(const ReportExport* report_export,
                                                          const std::string& fn,
                                                          const std::string& resource_dir,
                                                          bool interaction_mode)> ExporterCreator;

    /// exporters of the modes that are not built in, added by plugins (e.g. DocX)
    DECLARE_CREATOR_REGISTRY(exporterRegistry, ReportExportMode, ExporterCreator)

    // ReportExport(const std::string& class_name,
    //              const std::string& instance_name,
    //              TaskManager* task_manager);
    /// @brief Constructor backed by a json reference
    ReportExport(nlohmann::json& config, Configurable* parent, ITaskProvider& task_manager);
    virtual ~ReportExport();

    AppState& appState() const;
    LicenseManager& licenseManager() const;

    ResultT<nlohmann::json> exportReport(TaskResult& result,
                                         ReportExportMode mode,
                                         const std::string& fn,
                                         const std::string& resource_dir,
                                         const std::string& section = std::string(),
                                         bool interaction_mode = true);

    ReportExportSettings& settings() { return settings_; }
    const ReportExportSettings& settings() const { return settings_; }

    // defaults of an export: directory next to the database, file named after the result
    std::string defaultExportDir(const TaskResult& result) const;
    static std::string defaultReportFilename(const TaskResult& result, ReportExportMode mode);

    const std::string& status() const { return status_; }
    double progress() const { return progress_; }

    const std::string& createdFile() const { return created_file_; } // file of the last export to open for the user, empty if none

signals:
    void progressChanged();

private:
    ITaskProvider& task_manager_;

    std::unique_ptr<ReportExporter> createExporter(ReportExportMode mode,
                                                   const std::string& fn,
                                                   const std::string& resource_dir,
                                                   bool interaction_mode) const;
    void updateProgress(ReportExporter* exporter);

    ReportExportSettings settings_;

    std::string status_;
    double      progress_ = 0.0;

    std::string created_file_;       // see createdFile()
    int         logged_percent_ = 0; // last progress in the log, in percent
};

} // namespace ResultReport
