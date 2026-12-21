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

#include <cstdint>
#include "configurable.h"
#include "subconfigurablefactory.h"
#include "reconstructorbase.h"
#include "task.h"
#include "global.h"
#include "json_fwd.hpp"

#include <QObject>
#include <QString>

#include <memory>
#include <future>

class TaskManager;
class DBContent;
class LoadOperation;
class Buffer;
class ReconstructorBase;

class ViewPointGenVP;
class ViewPointGenAnnotation;

namespace dbContent
{
class Variable;
class MetaVariable;
}


class COMPASS_TASK_API ReconstructorTask : public Task, public Configurable
{
    Q_OBJECT

public:
    // applies parameters from --reconstruct_references_cfg; intercepts the session-only
    // data timeframe restriction (data_timestamp_min/max, equivalent to the dialog first
    // tab), which is deliberately not a persisted parameter
    virtual Result applyJSONParameters(const nlohmann::json& params_json) override;

    struct DebugSettings
    {
        std::set<unsigned int> debug_utns_;
        std::set<std::uint64_t> debug_rec_nums_;

        boost::posix_time::ptime debug_timestamp_min_;
        boost::posix_time::ptime debug_timestamp_max_;

        bool debug_ {false};
        bool debug_association_ {false};
        bool debug_outlier_detection_ {false};
        bool debug_geo_altitude_correction_ {false}; // not yet set using gui
        bool debug_reference_calculation_ {false};
        bool debug_kalman_chains_ {false};
        bool debug_jpda_ {false};
        bool debug_tentative_targets_ {false};
        bool debug_write_reconstruction_viewpoints_ {false};

        bool analyze_ {false};
        bool analyze_association_ {false};
        bool analyze_outlier_detection_ {false};
        bool analyze_accuracy_estimation_ {false};
        bool analyze_bias_correction_ {false};
        bool analyze_geo_altitude_correction_ {false};

        bool stats_ {false};
        bool stats_reference_calculation_ {false};
        bool stats_kalman_chains_ {false};
        bool stats_jpda_ {false};
        bool stats_tentative_targets_ {false};
        bool stats_adsb_ {false};
        bool stats_association_ {false};

        bool debugUTN(unsigned int utn) { return debug_utns_.count(utn); }
        bool debugRecNum(std::uint64_t rec_num) { return debug_rec_nums_.count(rec_num); }

        double grid_max_resolution_{0.0005};
        unsigned int max_num_grid_cells_ {500};
    };

signals:
    void configChanged();

    // progress of a run, shown by the UI (progressText(), progressValue(), progressCancellable(), done())
    void progressStartedSignal();
    void progressChangedSignal();
    void progressEndedSignal(); // run without user interaction done: the display closes itself

public slots:
    void deleteCalculatedReferencesDoneSlot();
    void deleteTargetsDoneSlot();
    void deleteAssociationsDoneSlot();

    void sectorsChangedSlot();

    void loadingDoneSlot();

    void processingDoneSlot();
    void writeDoneSlot();

    void updateProgressSlot(const QString& msg, bool add_slice_progress, int slice_idx = -1); // -1 = current_slice_idx_

public:
    // reconstructors by class name, display name = reconstructor name (current_reconstructor_str_), one instance per class
    DECLARE_SUBCONFIGURABLE_FACTORY(reconstructorFactory, ReconstructorBase, ReconstructorTask, OnePerClass)

    ReconstructorTask(nlohmann::json& config, TaskManager* parent);

    // progress of the running (or last) run
    const QString& progressText() const { return progress_text_; } // rich text
    int progressValue() const { return progress_value_; }          // 0..100
    bool progressCancellable() const { return progress_cancellable_; }

    void cancelRun(); // cancels the running reconstruction, returns once all of it has stopped
    virtual ~ReconstructorTask();

    virtual bool canRun() override;
    virtual void run() override;

    std::string currentReconstructorStr() const;
    void currentReconstructorStr(const std::string& value);

    static const std::string ScoringUMReconstructorName;
    static const std::string ProbImmReconstructorName;

    ReconstructorBase* currentReconstructor() const;
    ReconstructorBase* reconstructor(const std::string& class_name) const;
    std::string reconstructorClassName(const std::string& reconstructor_name) const;

    std::set<unsigned int> disabledDataSources() const;

    bool useDStype(const std::string& ds_type) const;
    void useDSType(const std::string& ds_type, bool value);
    bool useDataSource(unsigned int ds_id) const;
    void useDataSource(unsigned int ds_id, bool value);
    bool useDataSourceLine(unsigned int ds_id, unsigned int line_id) const;
    void useDataSourceLine(unsigned int ds_id, unsigned int line_id, bool value);
    Result overrideSensorUsage(const nlohmann::json& usage);

    std::set<unsigned int> unusedDSIDs() const;
    std::map<unsigned int, std::set<unsigned int>> unusedDSIDLines() const;

    bool useSectorsExtend() const;
    void useSectorsExtend(bool value);
    
    const std::map<std::string, bool>& usedSectors() const;
    void useSector(const std::string& sector_name, bool value);

    float sectorDeltaDeg() const { return sector_delta_deg_; }
    void sectorDeltaDeg(float value) { sector_delta_deg_ = value; }

    ReconstructorBase::DataSlice& processingSlice();
    const ReconstructorBase::DataSlice& processingSlice() const;

    std::unique_ptr<ViewPointGenVP> getDebugViewpoint(const std::string& name, const std::string& type) const; // loads no data
    std::unique_ptr<ViewPointGenVP> getDebugViewpointWithData(const std::string& name, const std::string& type) const; // loads all data
    std::unique_ptr<ViewPointGenVP> getDebugViewpointForUTN(std::uint64_t utn, const std::string& name_prefix="") const; // loads the UTN

    bool skipReferenceDataWriting() const;
    void skipReferenceDataWriting(bool newSkip_reference_data_writing);

    void checkReconstructor();

    virtual void updateFeatures() override final;
    virtual void initTask() override final;

    DebugSettings& debugSettings() { return debug_settings_; }

protected:
    virtual void childCreated(Configurable* child) override;
    void deleteCalculatedReferences();

    void loadDataSlice();
    // per-content load WHERE for the current slice via the shared clause toolkit
    // (half-open timestamp bounds + optional sector bbox on target-report content)
    std::string loadFilterClause(const std::string& dbcontent_name, bool has_bbox,
                                 double lat_min, double lat_max,
                                 double long_min, double long_max);
    void processLoadedSliceIfReady();
    void processDataSlice();
    void writeDataSlice();
    void endReconstruction();

    std::string current_reconstructor_str_;

    nlohmann::json use_dstypes_; // dstype -> bool
    nlohmann::json use_data_sources_; // ds_id -> bool
    nlohmann::json use_data_sources_lines_; // ds_id -> line_id -> bool

    bool use_sectors_extend_{false};
    std::map<std::string, bool> used_sectors_;
    float sector_delta_deg_ {0.1};

    std::vector<std::unique_ptr<ReconstructorBase>> reconstructors_; // one per factory class, have to be reset after each calculation

    bool    progress_active_      {false}; // progress shown (from run start until cancel or end)
    QString progress_text_;                // see progressText()
    int     progress_value_       {0};
    bool    progress_cancellable_ {false}; // interactive runs, after the deletion of previous results
    int     progress_logged_      {0};     // last progress in the log, in percent

    boost::posix_time::ptime run_start_time_;
    boost::posix_time::ptime run_start_time_after_del_;

    size_t current_slice_idx_ = 0;
    bool write_initialized_ = false;

    std::shared_ptr<LoadOperation> load_op_; // isolated per-slice batch load
    std::unique_ptr<ReconstructorBase::DataSlice> loading_slice_;
    bool loading_data_ {false};
    std::unique_ptr<ReconstructorBase::DataSlice> processing_slice_;
    std::unique_ptr<ReconstructorBase::DataSlice> writing_slice_;
    std::unique_ptr<ReconstructorBase::DataSlice> last_slice_;

    DebugSettings debug_settings_;

    std::future<void> delcalcref_future_;
    std::future<void> deltgts_future_;
    std::future<void> delassocs_future_;
    std::future<void> process_future_;
    bool processing_data_slice_ {false};
    bool cancelled_ {false};

    bool skip_reference_data_writing_ {false};

    //mutable std::map<std::pair<std::string,std::string>, std::unique_ptr<ViewPointGenVP>> debug_viewpoints_;
};
