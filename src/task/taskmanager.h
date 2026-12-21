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

#include "compass_task_export.h"

#include <QObject>

#include "configurable.h"
#include "itaskprovider.h"
#include "imanager.h"
#include "taskdefs.h"
#include "task.h"
#include "reportdefs.h"

#include <memory>
#include "result.h"

#include <boost/optional.hpp>

class AppState;
class LogStore;
class DBInterface;
class DBContentManager;
class LicenseManager;
class JobManager;
class UnitManager;
class ProjectionManager;
class ViewManager;
class EvaluationManager;
class FilterManager;
class CreateARTASAssociationsTask;
class GPSTrailImportTask;
//class GPSImportCSVTask;
class ASTERIXImportTask;
class ViewPointsImportTask;
class RadarPlotPositionCalculatorTask;
class ReconstructorTask;
class AnalyzeDataSourceTask;
class TaskResult;
class TaskResultDB;
class ViewableDataConfig;

namespace context
{
    class DBContextManager;
}

namespace ResultReport
{
    class Report;
    class SectionContent;
    class Section;
    class ReportExport;
}

class COMPASS_TASK_API TaskManager : public QObject, public Configurable, public ITaskProvider, public IManager
{
    Q_OBJECT

signals:
    void startInspectionSignal();
    void expertModeChangedSignal();

    void quitRequestedSignal ();

    void taskResultsChangedSignal();
    void taskResultHeaderChangedSignal(const QString& result_name);

    // for the task results UI
    void resultsBusyChangedSignal(bool busy) const; // a result is written or its content loaded
    void databaseAboutToCloseSignal();             // release report reads of the database
    void storeBackupSectionSignal();
    void restoreBackupSectionSignal();
    void selectResultIDSignal(const std::string& id, bool show_figure); // select in the results widget
    void taskRadarPlotPositionsDoneSignal();

    // a report export run (export_dir as used, interactive: started by the UI, which shows its own dialog)
    void reportExportStartedSignal(const std::string& result_name,
                                   ResultReport::ReportExportMode mode,
                                   const std::string& export_dir,
                                   const std::string& section,
                                   bool interactive);
    void reportExportDoneSignal();

public slots:
    void databaseOpenedSlot();
    void databaseAboutToCloseSlot();
    void databaseClosedSlot();

public:
    // TaskManager(const std::string& class_name, const std::string& instance_name, COMPASS* compass);
    TaskManager(nlohmann::json& config,
                Configurable& parent,
                AppState& app_state,
                LogStore& log_store,
                DBInterface& db_interface,
                DBContentManager& dbcont_man);

    AppState& appState() override { return app_state_; }
    LogStore& logStore() { return log_store_; }
    DBInterface& dbInterface() override { return db_interface_; }
    DBContentManager& dbContentManager() override { return dbcont_man_; }
    LicenseManager& licenseManager() override;

    // peers, set by the composition root
    void setManagers(ViewManager& view_manager,
                     EvaluationManager& eval_manager,
                     FilterManager& filter_manager,
                     context::DBContextManager& ctx_man,
                     JobManager& job_manager,
                     UnitManager& unit_manager,
                     ProjectionManager& proj_man,
                     LicenseManager& license_manager);
    bool checkWired() const override;

    ViewManager& viewManager() override;
    EvaluationManager& evaluationManager();
    FilterManager& filterManager();
    context::DBContextManager& dbContextManager();
    JobManager& jobManager();
    UnitManager& unitManager();
    ProjectionManager& projectionManager();

    virtual ~TaskManager();

    void init();
    void shutdown();

    std::map<std::string, Task*> tasks() const;

    void runTask(const std::string& task_name);

    void updateFeatures();

    ASTERIXImportTask& asterixImporterTask() const;
    ViewPointsImportTask& viewPointsImportTask() const;
    GPSTrailImportTask& gpsTrailImportTask() const;
    //GPSImportCSVTask& gpsImportCSVTask() const;
    RadarPlotPositionCalculatorTask& radarPlotPositionCalculatorTask() const;
    CreateARTASAssociationsTask& createArtasAssociationsTask() const;
    ReconstructorTask& reconstructReferencesTask() const;
    AnalyzeDataSourceTask& analyzeMLATDataSourceTask() const;
    AnalyzeDataSourceTask& analyzeADSBDataSourceTask() const;
    AnalyzeDataSourceTask& analyzeSMRDataSourceTask() const;
    /// Analyze task bound to the DSType ("MLAT", "ADSB", "SMR"), nullptr if unknown.
    AnalyzeDataSourceTask* analyzeDataSourceTask(const std::string& ds_type) const;

    void beginTaskResultWriting(const std::string& name,
                                task::TaskResultType type,
                                bool clear_existing = true) override;
    bool hasCurrentResult() const override;
    std::shared_ptr<TaskResult>& currentResult() override;
    std::shared_ptr<ResultReport::Report>& currentReport() override;
    void endTaskResultWriting(bool store_result,
                              bool show_progress = false) override;

    const std::map<unsigned int, std::shared_ptr<TaskResult>>& results() const;
    std::shared_ptr<TaskResult> result(unsigned int id) const; // get existing result
    std::shared_ptr<TaskResult> result(const std::string& name) const override; // get existing result
    bool hasResult (const std::string& name) const override;
    bool removeResult(const std::string& name, 
                      bool inform_changes = true);
    // empty export_dir / filename = the defaults of ReportExport
    ResultT<nlohmann::json> exportResult(const std::string& name,
                                         ResultReport::ReportExportMode mode,
                                         const std::string& export_dir,
                                         const std::string& filename,
                                         const std::string& section,
                                         bool interactive);
    ResultReport::ReportExport& reportExport() { return *report_export_; }
    
    std::shared_ptr<TaskResult> createResult(unsigned int id,
                                             task::TaskResultType type) override;

    void resultHeaderChanged(const TaskResult& result) override;
    void resultContentChanged(const TaskResult& result) override;

    void setViewableDataConfig(const nlohmann::json::object_t& data,
                               bool load_blocking = false,
                               bool open_view_deck = false) override;
    void unsetViewableDataConfig() override;

    std::shared_ptr<ResultReport::SectionContent> loadContent(ResultReport::Section* section,
                                                              unsigned int content_id,
                                                              bool show_progress = false) const override;

    ResultT<nlohmann::json> loadResultContent(unsigned int result_id) const override;

    void storeBackupSection() override;
    void restoreBackupSection() override;

    void selectResultID(const std::string& id, bool show_figure) override;

protected:
    GenerateResult generateSubConfigurable_impl(nlohmann::json& child_json) override;
    virtual void checkSubConfigurables() override;

    void addTask(const std::string& class_name, Task* task);

    std::shared_ptr<TaskResult> getOrCreateResult(const std::string& name, 
                                                  task::TaskResultType type);
    void loadResults();
    void clearResults();
    /// rebuilds the Report Variable registry of the DBContentManager from the stored results
    void updateReportContents();
    boost::optional<unsigned int> findResult(const std::string& name) const;

    AppState&         app_state_;
    LogStore&         log_store_;
    DBInterface&      db_interface_;
    DBContentManager& dbcont_man_;

    // peers, set by the composition root
    ViewManager*               view_manager_    = nullptr;
    EvaluationManager*         eval_manager_    = nullptr;
    FilterManager*             filter_manager_  = nullptr;
    context::DBContextManager* ctx_man_         = nullptr;
    JobManager*                job_manager_     = nullptr;
    UnitManager*               unit_manager_    = nullptr;
    ProjectionManager*         proj_man_        = nullptr;
    LicenseManager*            license_manager_ = nullptr;

    // tasks
    std::unique_ptr<ASTERIXImportTask> asterix_importer_task_;
    std::unique_ptr<ViewPointsImportTask> view_points_import_task_;
    std::unique_ptr<GPSTrailImportTask> gps_trail_import_task_;
    //std::unique_ptr<GPSImportCSVTask> gps_import_csv_task_;
    std::unique_ptr<RadarPlotPositionCalculatorTask> radar_plot_position_calculator_task_;
    std::unique_ptr<CreateARTASAssociationsTask> create_artas_associations_task_;
    std::unique_ptr<ReconstructorTask> reconstruct_references_task_;
    std::unique_ptr<AnalyzeDataSourceTask> analyze_mlat_data_source_task_;
    std::unique_ptr<AnalyzeDataSourceTask> analyze_adsb_data_source_task_;
    std::unique_ptr<AnalyzeDataSourceTask> analyze_smr_data_source_task_;

    std::map<std::string, Task*> tasks_;

    std::map<unsigned int, std::shared_ptr<TaskResult>> results_; // id -> result
    std::shared_ptr<TaskResult> current_result_;

    std::unique_ptr<TaskResultDB> result_db_; // persistence of the results

    std::unique_ptr<ResultReport::ReportExport> report_export_;

    // shared with ViewManager so it cannot be released while a load it started is in flight
    std::shared_ptr<ViewableDataConfig> viewable_data_cfg_;
};
