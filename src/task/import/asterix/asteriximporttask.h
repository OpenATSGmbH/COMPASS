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

#include "asteriximportsettings.h"
#include "asterixdecodejob.h"
#include "asterixpostprocess.h"
#include "configurable.h"
#include "json_fwd.hpp"
#include "asterixjsonmappingjob.h"
#include "asterixpostprocessjob.h"
#include "asterixjsonparsingschema.h"
#include "asteriximportsource.h"
#include "asterixtimestampcalculator.h"
#include "task.h"
#include "appmode.h"

#include <QObject>

#include <memory>


class DBContentManager;
class TaskManager;

class ASTERIXNetworkReplaySender;

class QTimer;

namespace jASTERIX
{
class jASTERIX;
}

namespace dbContent
{
class CalculationPlan;
}

/**
*/
struct ASTERIXFileInfo
{
    std::string filename_;
    //unsigned int line_id_ {0}; // TODO rework

    bool decoding_tried_ {false};
    std::string decoding_info_str_;

    nlohmann::json analysis_info_;
    bool errors_found_{false};
};

/**
*/
class COMPASS_TASK_API ASTERIXImportTask : public Task, public Configurable
{
    Q_OBJECT

signals:
    void configChanged();
    void decodingStateChanged();
    void sourceUsageChanged();

    // progress of a file import, shown by the UI (fileProgressStatus(), fileProgressWriting())
    void fileProgressStartedSignal();
    void fileProgressChangedSignal();
    void fileProgressDoneSignal();

    // a replay with stop at end has finished while live: live mode should be stopped
    void liveStopRequestedSignal();

public slots:
    void decodeASTERIXDoneSlot();
    void addDecodedASTERIXSlot();

    void mapJSONDoneSlot();

    void timestampCalculationDoneSlot();

    void postprocessDoneSlot();

    void insertDoneSlot();

    void checkDataReceivedSlot(); // calls live update function if no data was received

    void replaySenderDoneSlot();

    void appModeSwitchSlot (AppMode app_mode_previous, AppMode app_mode_current);

public:
    ASTERIXImportTask(nlohmann::json& config, TaskManager* parent);
    virtual ~ASTERIXImportTask();

    void asterixFileFraming(const std::string& asterix_framing);
    void asterixDecoderConfig(const std::string& asterix_decoder_cfg);

    virtual bool canRun() override;
    virtual void run() override;

    virtual void stop() override;
    bool isRunning() const;
    bool waitForFinished(int timeout_ms = FinishTimeoutMs);

    static const int FinishTimeoutMs = 60000;

    const ASTERIXImportSource& source() const { return source_; }
    ASTERIXImportSource& source() { return source_; }

    bool requiresFixedFraming() const;

    std::shared_ptr<jASTERIX::jASTERIX> jASTERIX(bool refresh = false) const;
    
    bool hasConfiguratonFor(unsigned int category);
    bool decodeCategory(unsigned int category);
    void decodeCategory(unsigned int category, bool decode);
    std::string editionForCategory(unsigned int category);
    std::string refEditionForCategory(unsigned int category);
    std::string spfEditionForCategory(unsigned int category);

    std::shared_ptr<ASTERIXJSONParsingSchema> schema() const;

    unsigned int numPacketsInProcessing() const;

    ASTERIXImportTaskSettings& settings();

    ASTERIXDecoderBase* decoder() { return decoder_.get(); }
    const ASTERIXDecoderBase* decoder() const { return decoder_.get(); }

    bool hasError() const { return error_; }
    const std::string& error() const { return error_message_; }

    // file import progress (see the file progress signals)
    const ASTERIXDecodeStatus& fileProgressStatus() const { return file_progress_status_; }
    bool fileProgressWriting() const { return file_progress_writing_; }
    void abortFileImport() { file_abort_requested_ = true; } // stops the file import on the next decode update

    // network replay (live simulation from IOSS recordings, see ASTERIXNetworkReplaySender)
    bool prepareReplay(const std::vector<std::string>& filenames, float speed,
                       const std::string& line_key, bool stop_at_end, std::string& error);
    void startReplay(); // requires prepareReplay, call after run()
    bool hasReplay() const { return !replay_senders_.empty(); }

    void testFileDecoding();

protected:
    GenerateResult generateSubConfigurable_impl(nlohmann::json& child_json) override;
    virtual void checkSubConfigurables() override;

    void reset();

    void insertData(); // inserts queued job buffers
    void checkAllDone();
    void logRAMUsage(const std::string& context);

    bool maxLoadReached();
    void updateFileProgress(bool force=false);

    void onConfigurationChanged(const std::vector<std::string>& changed_params) override;

    void initjASTERIX() const;        // create decoder, validate framings - no context needed
    void configurejASTERIX() const;   // apply context category configs to decoder - needs context
    void refreshjASTERIX() const;     // init + configure

    void sourceChanged();

    void beginResultReport();
    void buildResultReport(const boost::posix_time::ptime& end_time);

    DBContentManager& dbcontent_man_;

    ASTERIXImportTaskSettings settings_;
    ASTERIXImportSource       source_;

    std::unique_ptr<QTimer> data_received_timer_;

    mutable std::shared_ptr<jASTERIX::jASTERIX> jasterix_;
    mutable std::string last_applied_asterix_config_; // signature of last config applied by configurejASTERIX, for logging
    ASTERIXPostProcess post_process_;

    //sub-configurables
    std::shared_ptr<ASTERIXJSONParsingSchema>     schema_;

    std::unique_ptr<ASTERIXDecoderBase> decoder_;
    std::shared_ptr<ASTERIXDecodeJob>   decode_job_;

    std::vector<std::unique_ptr<ASTERIXNetworkReplaySender>> replay_senders_;
    bool replay_stop_at_end_ {false};
    
    std::string current_data_source_name_; // used to check for decode file changes

    bool file_decoding_tested_ {false};

    bool running_ {false};

    unsigned int num_packets_in_processing_{0};
    unsigned int num_packets_total_{0};
    unsigned int num_records_ {0};

    std::vector<std::shared_ptr<ASTERIXJSONMappingJob>>         json_map_jobs_;
    ASTERIXTimestampCalculator ts_calculator_;
    //std::future<void> ts_calc_future_;
    std::vector<std::shared_ptr<ASTERIXPostprocessJob>>         postprocess_jobs_;
    std::shared_ptr<const dbContent::CalculationPlan>           calc_plan_; // built in run(), main thread
    std::map<std::string, std::shared_ptr<Buffer>>              accumulated_buffers_;
    std::vector<std::map<std::string, std::shared_ptr<Buffer>>> queued_insert_buffers_;

    boost::posix_time::ptime import_date_; // UTC day of the running import, set in run()
    boost::posix_time::ptime start_time_;
    boost::posix_time::ptime last_insert_time_;
    boost::posix_time::ptime last_file_progress_time_;
    std::string              last_file_progress_filename_; // file shown in the progress dialog

    bool                file_progress_active_  {false}; // file progress announced and not done yet
    ASTERIXDecodeStatus file_progress_status_;          // last decode status of the file progress
    bool                file_progress_writing_ {false}; // decoding done, the queued data is being written
    bool                file_abort_requested_  {false}; // see abortFileImport()

    boost::posix_time::ptime last_live_update_time_;

    bool error_{false};
    std::string error_message_;

    bool insert_active_{false};

    std::set<int> added_data_sources_;

    bool insert_slot_connected_ {false};
    bool all_done_{false};

    float max_process_ram_gb_{0.0f};
};
