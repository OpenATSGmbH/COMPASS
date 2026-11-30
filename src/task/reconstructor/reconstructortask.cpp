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

#include "reconstructortask.h"
#include "logmodel.h"
#include "appstate.h"
#include "dialogs.h"

#include "reconstructortaskdialog.h"
#include "db_context_manager.h"
#include "data_source.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataengine.h"
#include "dbcontent/dbcontentdb.h"
#include "dbcontent/loadoperation.h"
#include "dbcontent/variable/variableset.h"
#include "filtermanager.h"
#include "dbfiltercondition.h"
#include "filterclause.h"
#include "idbvariableresolver.h"
#include "global.h"
#include "stringconv.h"
#include "taskmanager.h"
#include "viewmanager.h"
#include "buffer.h"
#include "simplereconstructor.h"
#include "simpleaccuracyestimator.h"
#include "timeconv.h"
#include "number.h"
#include "dbinterface.h"
#include "metavariable.h"
#include "async.h"
#include "evaluationmanager.h"
#include "viewpointgenerator.h"
#include "projectionmanager.h"
#include "dbcontent/variable/calculationplan.h"
#include "projection.h"
#include "licensemanager.h"
#include "sectorlayer.h"
#include "system.h"

#include "report/report.h"
#include "report/section.h"
#include "report/sectioncontenttable.h"

#include <QApplication>
#include <QMessageBox>
#include <QProgressDialog>
#include <QThread>
#include <QPushButton>
#include <QLabel>
#include <QElapsedTimer>


#include <future>

using namespace std;
using namespace Utils;
using namespace dbContent;

const std::string ReconstructorTask::ScoringUMReconstructorName {"Scoring + UMKalman"};
const std::string ReconstructorTask::ProbImmReconstructorName {"Probabilistic + IMM"};

namespace
{

std::unique_ptr<ReconstructorBase> createSimpleReconstructor(nlohmann::json& config, ReconstructorTask& task)
{
    std::unique_ptr<AccuracyEstimatorBase> acc_estimator(new SimpleAccuracyEstimator());

    return std::unique_ptr<ReconstructorBase>(new SimpleReconstructor(config, std::move(acc_estimator), &task));
}

} // namespace

/**
 * Built-in reconstructors, plus the plugin reconstructors without creator (set by their plugin's initCore(), e.g. ProbIMM).
 */
ReconstructorTask::reconstructorFactoryType& ReconstructorTask::reconstructorFactory()
{
    static reconstructorFactoryType factory = { { "SimpleReconstructor",  &createSimpleReconstructor, ScoringUMReconstructorName },
                                                { "ProbIMMReconstructor", nullptr,                    ProbImmReconstructorName,
                                                  "", CreationSource::Plugin } };
    return factory;
}

ReconstructorTask::ReconstructorTask(nlohmann::json& config, TaskManager* parent)
    : Task(*parent),
    Configurable(config, parent)
{
    tooltip_ = "Associate target reports and calculate reference trajectories based on all DB Content.";

    registerParameter("use_dstypes", &use_dstypes_, nlohmann::json::object());
    registerParameter("use_data_sources", &use_data_sources_, nlohmann::json::object());
    registerParameter("use_data_sources_lines", &use_data_sources_lines_, nlohmann::json::object());

    registerParameter("current_reconstructor_str", &current_reconstructor_str_, {});

    registerParameter("skip_reference_data_writing", &skip_reference_data_writing_, false);

    if (reconstructorClassName(current_reconstructor_str_).empty())
        current_reconstructor_str_ = ScoringUMReconstructorName;

    registerParameter("debug", &debug_settings_.debug_, debug_settings_.debug_);
    registerParameter("debug_association", &debug_settings_.debug_association_,
                      debug_settings_.debug_association_);
    registerParameter("debug_outlier_detection", &debug_settings_.debug_outlier_detection_,
                      debug_settings_.debug_outlier_detection_);
    registerParameter("debug_reference_calculation", &debug_settings_.debug_reference_calculation_,
                      debug_settings_.debug_reference_calculation_);
    registerParameter("debug_kalman_chains", &debug_settings_.debug_kalman_chains_,
                      debug_settings_.debug_kalman_chains_);
    registerParameter("debug_jpda", &debug_settings_.debug_jpda_,
                      debug_settings_.debug_jpda_);
    registerParameter("debug_tentative_targets", &debug_settings_.debug_tentative_targets_,
                      debug_settings_.debug_tentative_targets_);
    registerParameter("debug_write_reconstruction_viewpoints",
                      &debug_settings_.debug_write_reconstruction_viewpoints_,
                      debug_settings_.debug_write_reconstruction_viewpoints_);

    registerParameter("analyze", &debug_settings_.analyze_, debug_settings_.analyze_);
    registerParameter("analyze_association", &debug_settings_.analyze_association_,
                      debug_settings_.analyze_association_);
    registerParameter("analyze_outlier_detection", &debug_settings_.analyze_outlier_detection_,
                      debug_settings_.analyze_outlier_detection_);
    registerParameter("analyze_accuracy_estimation", &debug_settings_.analyze_accuracy_estimation_,
                      debug_settings_.analyze_accuracy_estimation_);
    registerParameter("analyze_bias_correction", &debug_settings_.analyze_bias_correction_,
                      debug_settings_.analyze_bias_correction_);
    registerParameter("analyze_geo_altitude_correction", &debug_settings_.analyze_geo_altitude_correction_,
                      debug_settings_.analyze_geo_altitude_correction_);

    registerParameter("stats", &debug_settings_.stats_,
                      debug_settings_.stats_);
    registerParameter("stats_reference_calculation", &debug_settings_.stats_reference_calculation_,
                      debug_settings_.stats_reference_calculation_);
    registerParameter("stats_kalman_chains", &debug_settings_.stats_kalman_chains_,
                      debug_settings_.stats_kalman_chains_);
    registerParameter("stats_jpda", &debug_settings_.stats_jpda_,
                      debug_settings_.stats_jpda_);
    registerParameter("stats_tentative_targets", &debug_settings_.stats_tentative_targets_,
                      debug_settings_.stats_tentative_targets_);
    registerParameter("stats_adsb", &debug_settings_.stats_adsb_,
                      debug_settings_.stats_adsb_);
    registerParameter("stats_association", &debug_settings_.stats_association_,
                      debug_settings_.stats_association_);

    registerParameter("sector_delta_deg", &sector_delta_deg_, sector_delta_deg_);

    createSubConfigurables();
}

ReconstructorTask::~ReconstructorTask()
{
}

void ReconstructorTask::childCreated(Configurable* child)
{
    auto rec = dynamic_cast<ReconstructorBase*>(child);
    traced_assert(rec);
    traced_assert(!reconstructor(rec->className()));

    reconstructors_.emplace_back(rec);

    connect(rec, &ReconstructorBase::configChanged, this, &ReconstructorTask::configChanged);
}

void ReconstructorTask::initTask()
{
}

void ReconstructorTask::checkReconstructor()
{
    const auto& license_manager = manager().licenseManager();

    // licensed and its plugin present
    const bool probimm_usable = license_manager.componentEnabled(license::License::ComponentProbIMMReconstructor) &&
                                !reconstructorClassName(ProbImmReconstructorName).empty();

    if (!probimm_usable && currentReconstructorStr() == ProbImmReconstructorName)
        currentReconstructorStr(ScoringUMReconstructorName);
    else if (probimm_usable && currentReconstructorStr() != ProbImmReconstructorName)
        currentReconstructorStr(ProbImmReconstructorName);
}

void ReconstructorTask::updateFeatures()
{
    checkReconstructor();
}

bool ReconstructorTask::canRun()
{
    traced_assert(currentReconstructor());

    bool has_data       = manager().dbContentManager().hasData();
    bool has_next_slice = has_data && currentReconstructor()->hasNextTimeSlice();

    loginf << "has_data " << has_data << " has_next_slice " << has_next_slice;

    return has_data && has_next_slice;
}

/**
 * Notice: queued callers pass slice_idx explicitly, current_slice_idx_ may have moved on until the slot runs.
 */
void ReconstructorTask::updateProgressSlot(const QString& msg, bool add_slice_progress, int slice_idx)
{
    logdbg << "slice " << add_slice_progress
           << " dialog " << (progress_dialog_ != nullptr);

    if (!progress_dialog_)
        return;

    if (slice_idx < 0)
        slice_idx = (int)current_slice_idx_;

    int ns   = currentReconstructor()->numSlices();
    int sidx = std::max(0, std::min(slice_idx, ns - 1));

    if (done_)
        sidx = ns - 1;

    QString slice_p;
    if (ns >= 0)
        slice_p = " " + QString::number(sidx + 1) + "/" + QString::number(ns);

    QString pmsg = "<b>"+msg+"</b>";

    if (add_slice_progress)
        pmsg += "<b>"+slice_p+"</b>";

    double time_elapsed_s = Time::partialSeconds(boost::posix_time::microsec_clock::local_time() - run_start_time_);

    double progress = 0.0;

    if (ns >= 1)
    {
        if (done_)
            progress = 1.0;
        else
            progress = (double) sidx / (double) ns;
    }

    logdbg << "slice " << add_slice_progress
           << " dialog " << (progress_dialog_ != nullptr) << " progress " << progress << " done " << done_ ;

    pmsg += ("<br><br><div align='left'>Elapsed: "
             + String::timeStringFromDouble(time_elapsed_s, false)+ " </div>").c_str();

    if (ns && (sidx || done_) && !run_start_time_after_del_.is_not_a_date_time()) // do remaining time estimate if possible
    {
        double time_elapsed_after_del_s = Time::partialSeconds(boost::posix_time::microsec_clock::local_time()
                                                               - run_start_time_after_del_);

        double seconds_per_slice = time_elapsed_after_del_s / (float) (sidx + 1);

        int num_slices_remaining = ns - sidx; // not -1, since will display and async run
        double time_remaining_s = num_slices_remaining * seconds_per_slice;

        logdbg << "current_slice_idx " << sidx
               << " ns " << ns << " num_slices_remaining " << num_slices_remaining
               << " time_remaining_s " << time_remaining_s;

        if (done_)
            pmsg += ("<div align='right'>Remaining: "
                     + String::timeStringFromDouble(0, false)+ " </div>").c_str();
        else
            pmsg += ("<div align='right'>Remaining: "
                     + String::timeStringFromDouble(time_remaining_s, false)+ " </div>").c_str();

        const auto& counts = currentReconstructor()->assocCounts();

        auto& ctx_man = manager().dbContextManager();
        DBContentManager& dbcont_man = manager().dbContentManager();

        if (counts.size())
        {
            // ds_id -> dbcont id -> cnt

            map<string, string> tmp_rows;

            for (auto& ds_it : counts)
            {
                for (auto& dbcont_it : ds_it.second)
                {
                    unsigned int assoc_cnt = dbcont_it.second.first;
                    unsigned int unassoc_cnt = dbcont_it.second.second;

                    std::string ds_name = ctx_man.dataSource(ds_it.first)->name();
                    std::string dbcont_name = dbcont_man.dbContentWithId(dbcont_it.first);

                    string row_str;

                    row_str += "<tr>";

                    row_str += ("<td>"+ds_name+"</td>").c_str();
                    row_str += ("<td>"+dbcont_name+"</td>").c_str();

                    row_str += ("<td align='right'>"+to_string(assoc_cnt)+"</td>").c_str();

                    std::string assoc_perc_str;

                    if (assoc_cnt + unassoc_cnt)
                        assoc_perc_str += String::percentToString(
                                              (100.0*assoc_cnt/(float)(assoc_cnt+unassoc_cnt)))+"%";
                    else
                        assoc_perc_str += String::percentToString(0)+"%";

                    row_str += ("<td align='right'>"+assoc_perc_str+"</td>").c_str();

                    row_str += "</tr>";

                    tmp_rows[ds_name] = row_str;
                }
            }

            pmsg += "<br><br><table width=\"100%\">"
                    "<tr> <td><b>Data Source</b></td> <td><b>DBContent</b></td>"
                    " <td align='right'><b>Associated</b></td> <td></td> </tr>";

            for (auto& row_it : tmp_rows)
                pmsg += row_it.second.c_str();

            pmsg += "</table>";
                //<table>
                //  <tr>
                //    <th>Company</th>
                //    <th>Contact</th>
                //    <th>Country</th>
                //  </tr>
                //  <tr>
                //    <td>Alfreds Futterkiste</td>
                //    <td>Maria Anders</td>
                //    <td>Germany</td>
                //  </tr>
                //</table>
        }
    }

    progress_dialog_->setLabelText("<html>"+pmsg+"</html>");

    if (done_)
        progress_dialog_->setValue(progress_dialog_->maximum());
    else
        progress_dialog_->setValue(progress_dialog_->maximum() * progress);
    
    Async::waitAndProcessEventsFor(50);
}

std::string ReconstructorTask::currentReconstructorStr() const
{
    return current_reconstructor_str_;
}

void ReconstructorTask::currentReconstructorStr(const std::string& value)
{
    traced_assert(!reconstructorClassName(value).empty());

    current_reconstructor_str_ = value;
}

/**
 * Returns the class name of the reconstructor with the given name (= factory display name),
 * or an empty string if unknown.
 */
std::string ReconstructorTask::reconstructorClassName(const std::string& reconstructor_name) const
{
    const auto& factory = reconstructorFactory();

    for (const auto& class_name : factory.classNames())
        if (factory.displayName(class_name) == reconstructor_name)
            return class_name;

    return {};
}

ReconstructorBase* ReconstructorTask::currentReconstructor() const
{
    auto rec = reconstructor(reconstructorClassName(current_reconstructor_str_));
    traced_assert(rec);

    return rec;
}

/**
 * Returns the reconstructor of the given class, or nullptr if not existing.
 */
ReconstructorBase* ReconstructorTask::reconstructor(const std::string& class_name) const
{
    for (const auto& rec : reconstructors_)
        if (rec->className() == class_name)
            return rec.get();

    return nullptr;
}


std::set<unsigned int> ReconstructorTask::disabledDataSources() const
{
    std::set<unsigned int> disabled_ds;

    disabled_ds.insert(Number::dsIdFrom(currentReconstructor()->settings().ds_sac,
                                        currentReconstructor()->settings().ds_sic));

    if (current_reconstructor_str_ == ScoringUMReconstructorName)
    {
        for (const auto& [ds_id, ds] : manager().dbContextManager().activeContext().dataSources())
        {
            if (ds.name() == "CalcRef")
                disabled_ds.insert(ds.id());
        }
    }

    return disabled_ds;
}

void ReconstructorTask::run()
{
    traced_assert(canRun());

    loading_slice_ = nullptr;
    loading_data_ = false;
    processing_slice_ = nullptr;
    processing_data_slice_ = false;
    writing_slice_ = nullptr;
    last_slice_ = nullptr;

    cancelled_ = false;
    done_ = false;

    current_slice_idx_ = 0;
    write_initialized_ = false;

    delcalcref_future_ = {};
    deltgts_future_ = {};
    delassocs_future_ = {};
    process_future_ = {};

    ReconstructorBase::TargetsContainer::unspecific_acids_ = manager().appState().settings().unspecific_acids;

    manager().dbContentManager().clearAssociationsIdentifier();
    manager().dbInterface().startPerformanceMetrics();

    manager().beginTaskResultWriting(
        "Reconstruct References "+String::lineStrFrom(currentReconstructor()->settings().ds_line),
         task::TaskResultType::Generic);

    manager().logStore().logInfo("Reconstructor") << "running " << current_reconstructor_str_;

    Projection& projection = manager().projectionManager().currentProjection();
    projection.clearCoordinateSystems();
    projection.addAllCoordinateSystems();

    loginf << "started";

    run_start_time_ = boost::posix_time::microsec_clock::local_time();
    run_start_time_after_del_ = {};

    auto& section = manager().currentReport()->getSection("Overview");
    section.addTable("Info", 3, {"Name", "Value", "Comment"}, false);

    auto& table = section.getTable("Info");
    table.addRow({"Begin", Time::toString(run_start_time_), ""});

    QLabel* tmp_label = new QLabel();
    tmp_label->setTextFormat(Qt::RichText);

    progress_dialog_.reset(new QProgressDialog("Reconstructing...", "Cancel", 0, 100,
                                               Dialogs::statusDialogParent()));
    progress_dialog_->setObjectName("reconstruction_progress_dialog");
    progress_dialog_->setWindowTitle("Reconstructing References");
    progress_dialog_->setMinimumWidth(600);
    progress_dialog_->setLabel(tmp_label);
    progress_dialog_->setAutoClose(false);
    progress_dialog_->setAutoReset(false);
    progress_dialog_->setCancelButton(nullptr);
    // modal only for interactive runs: modality makes the window manager re-assert
    // focus on the dialog whenever its geometry changes, and the label (elapsed/
    // remaining times, association table) resizes it on every progress update -
    // in batch runs that steals os focus from other applications all the time
    progress_dialog_->setModal(allow_user_interactions_);
    // do not steal os focus from other applications when popping up
    progress_dialog_->setAttribute(Qt::WA_ShowWithoutActivating, true);

    progress_dialog_->show();

    if (cancelled_)
        return;

    updateProgressSlot("Deleting Previous References", false);

    manager().viewManager().clearDataInViews();

    manager().evaluationManager().clearData(); // in case there are previous results

    delcalcref_future_ = std::async(std::launch::async, [&] {
        {
            try
            {
                deleteCalculatedReferences();

                if (cancelled_)
                    return;

                QMetaObject::invokeMethod(this, "deleteCalculatedReferencesDoneSlot", Qt::QueuedConnection);
            }
            catch (const std::exception& e)
            {
                loginf << "delete calculated references threw exception '" << e.what() << "'";
                traced_assert(false);
            }
        }});
}

void ReconstructorTask::deleteCalculatedReferencesDoneSlot()
{
    loginf;

    updateProgressSlot("Deleting Previous Targets", false);

    DBContentManager& cont_man = manager().dbContentManager();

    deltgts_future_ = std::async(std::launch::async, [&] {
        {
            try
            {
                cont_man.deleteAllTargets();

                if (cancelled_)
                    return;

                QMetaObject::invokeMethod(this, "deleteTargetsDoneSlot", Qt::QueuedConnection);
            }
            catch (const std::exception& e)
            {
                loginf << "delete targets threw exception '" << e.what() << "'";
                traced_assert(false);
            }
        }});
}

void ReconstructorTask::deleteTargetsDoneSlot()
{
    loginf;

    updateProgressSlot("Deleting Previous Associations", false);

    DBContentManager& cont_man = manager().dbContentManager();

    delassocs_future_ = std::async(std::launch::async, [&] {
        {
            try
            {
                for (auto& dbcont_it : cont_man)
                {
                    if (dbcont_it.second->existsInDB() && dbcont_it.second->hasVariable("UTN"))
                    {
                        QMetaObject::invokeMethod(this, "updateProgressSlot", Qt::QueuedConnection,
                                                  Q_ARG(const QString&, "Deleting Previous Associations"),
                                                  Q_ARG(bool, false));

                        manager().dbContentManager().contentDB().clearAssociations(*dbcont_it.second);
                    }
                }

                if (cancelled_)
                    return;

                QMetaObject::invokeMethod(this, "deleteAssociationsDoneSlot", Qt::QueuedConnection);
            }
            catch (const std::exception& e)
            {
                loginf << "delete associations threw exception '" << e.what() << "'";
                traced_assert(false);
            }
        }});
}

void ReconstructorTask::deleteAssociationsDoneSlot()
{
    loginf;

    // enable canceling - interactive runs only: in batch runs a stray keystroke
    // landing in the (focus-stealing) dialog hit the cancel button / Escape-reject
    // and silently cancelled the whole run (observed 2026-08-19)
    traced_assert(progress_dialog_);

    if (allow_user_interactions_)
    {
        QPushButton* cancel_button = new QPushButton("Cancel");
        cancel_button->setObjectName("cancel_button");
        progress_dialog_->setCancelButton(cancel_button);

        connect(progress_dialog_.get(), &QProgressDialog::canceled,
                this, &ReconstructorTask::runCancelledSlot);
    }

    updateProgressSlot("Initializing", false);

    run_start_time_after_del_ = boost::posix_time::microsec_clock::local_time();

    currentReconstructor()->reset();

    if (cancelled_)
        return;

    loadDataSlice();
}

void ReconstructorTask::loadDataSlice()
{
    traced_assert(currentReconstructor());
    traced_assert(currentReconstructor()->hasNextTimeSlice());
    traced_assert(!loading_slice_);

    loginf;

    loading_slice_ = currentReconstructor()->getNextTimeSlice();

    traced_assert(loading_slice_);
    loading_data_ = true;

    loginf << "min " << Time::toString(loading_slice_->slice_begin_)
           << " max " << Time::toString(loading_slice_->next_slice_begin_)
           << " last " << loading_slice_->is_last_slice_;

    // optional sector bounding box, computed once and shared across contents
    bool has_bbox = false;
    double lat_min{0}, lat_max{0}, long_min{0}, long_max{0};

    if (use_sectors_extend_)
    {
        auto& ctx = manager().dbContextManager();

        bool first = true;
        double tmp_lat_min{0}, tmp_lat_max{0}, tmp_long_min{0}, tmp_long_max{0};

        for (auto& sect_it : used_sectors_)
        {
            traced_assert(ctx.hasSectorLayer(sect_it.first));

            if (!sect_it.second)
                continue;

            std::shared_ptr<SectorLayer> sect_lay = ctx.sectorLayer(sect_it.first);

            if (first)
            {
                tie(lat_min, lat_max) = sect_lay->getMinMaxLatitude();
                tie(long_min, long_max) = sect_lay->getMinMaxLongitude();
                first = false;
            }
            else
            {
                tie(tmp_lat_min, tmp_lat_max) = sect_lay->getMinMaxLatitude();
                tie(tmp_long_min, tmp_long_max) = sect_lay->getMinMaxLongitude();

                lat_min = min(lat_min, tmp_lat_min);
                lat_max = max(lat_max, tmp_lat_max);
                long_min = min(long_min, tmp_long_min);
                long_max = max(long_max, tmp_long_max);
            }
        }

        if (!first)
        {
            has_bbox = true;

            lat_min -= sector_delta_deg_;
            lat_max += sector_delta_deg_;
            long_min -= sector_delta_deg_;
            long_max += sector_delta_deg_;
        }
    }

    DBContentManager& dbcontent_man = manager().dbContentManager();

    std::set<std::string> targets;
    for (auto& dbcont_it : dbcontent_man)
    {
        logdbg << "start" << dbcont_it.first
               << " has data " << dbcont_it.second->hasData();

        if (!dbcont_it.second->hasData())
            continue;

        targets.insert(dbcont_it.first);
    }

    LoadRequest req;
    req.dbcontents_            = targets;
    req.apply_datasrc_filters_ = false;
    req.apply_view_filters_    = false;
    req.read_set_ = [this](const std::string& name) {
        return currentReconstructor()->getReadSetFor(name);
    };
    // per-slice load WHERE from the shared clause toolkit (half-open timestamp bounds via the
    // generic leaf; sector bbox only on target-report content), rendered per content up front
    req.custom_filter_clause_ = LoadRequest::perContentClause(
        targets,
        [this, has_bbox, lat_min, lat_max, long_min, long_max](const std::string& name) {
            return loadFilterClause(name, has_bbox, lat_min, lat_max, long_min, long_max);
        });

    // isolated per-slice batch load: filled by the engine, read in loadingDoneSlot;
    // the view dataset is never touched
    load_op_ = std::make_shared<LoadOperation>(dbcontent_man, req);
    connect(load_op_.get(), &LoadOperation::finishedSignal,
            this, &ReconstructorTask::loadingDoneSlot);
    dbcontent_man.dataEngine().load(load_op_);
}

/**
 * Per-content load WHERE for the current slice, built from the shared clause toolkit:
 * half-open timestamp bounds (>= slice begin, </<= next slice begin via the generic leaf)
 * plus the sector bounding box (Latitude/Longitude >=/<=) on target-report content only.
 */
std::string ReconstructorTask::loadFilterClause(
    const std::string& dbcontent_name, bool has_bbox,
    double lat_min, double lat_max, double long_min, double long_max)
{
    IDBVariableResolver& resolver   = manager().filterManager().variableResolver();
    DBContentManager& dbcontent_man = manager().dbContentManager();

    std::vector<FilterClause> parts;

    // sqlFor yields an empty clause for contents without the given variable, so no guards needed
    const std::string ts_var = dbcontent_vars::meta_var_timestamp_.name();

    parts.push_back(DBFilterCondition::sqlFor(
        resolver, dbcontent_name, ts_var, META_OBJECT_NAME,
        filter_op::greater_equal, std::to_string(Time::toLong(loading_slice_->slice_begin_))));

    parts.push_back(DBFilterCondition::sqlFor(
        resolver, dbcontent_name, ts_var, META_OBJECT_NAME,
        loading_slice_->is_last_slice_ ? filter_op::less_equal : filter_op::less,
        std::to_string(Time::toLong(loading_slice_->next_slice_begin_))));

    if (has_bbox && dbcontent_man.dbContent(dbcontent_name).containsTargetReports())
    {
        const std::string lat_var  = dbcontent_vars::meta_var_latitude_.name();
        const std::string long_var = dbcontent_vars::meta_var_longitude_.name();

        parts.push_back(DBFilterCondition::sqlFor(resolver, dbcontent_name, lat_var,
            META_OBJECT_NAME, filter_op::greater_equal, String::doubleToStringPrecision(lat_min, 10)));
        parts.push_back(DBFilterCondition::sqlFor(resolver, dbcontent_name, lat_var,
            META_OBJECT_NAME, filter_op::less_equal, String::doubleToStringPrecision(lat_max, 10)));
        parts.push_back(DBFilterCondition::sqlFor(resolver, dbcontent_name, long_var,
            META_OBJECT_NAME, filter_op::greater_equal, String::doubleToStringPrecision(long_min, 10)));
        parts.push_back(DBFilterCondition::sqlFor(resolver, dbcontent_name, long_var,
            META_OBJECT_NAME, filter_op::less_equal, String::doubleToStringPrecision(long_max, 10)));
    }

    return combineAnd(parts).sql;
}

void ReconstructorTask::loadingDoneSlot()
{
    loginf;

    traced_assert(loading_data_);
    loading_data_ = false;

    traced_assert(currentReconstructor());
    traced_assert(loading_slice_);

    if (cancelled_)
    {
        loading_slice_ = nullptr;
        load_op_ = nullptr;
        return;
    }

    bool last_slice = loading_slice_->is_last_slice_;

    loginf << "is_last_slice " << last_slice
           << " current_slice_idx " << current_slice_idx_;

    // add data to slice
    // @TODO: op state unchecked - a Failed/Cancelled load reconstructs the slice on partial data
    loading_slice_->data_ = load_op_->buffers();
    loading_slice_->has_data_ = !loading_slice_->data_.empty();
    loading_slice_->loading_done_ = true;
    load_op_ = nullptr; // release the operation

    for (auto& buf_it : loading_slice_->data_)
    {
        logdbg << buf_it.first << " size " << buf_it.second->size() 
        << " num prop " << buf_it.second->properties().size();
    }

    if (cancelled_)
        return;

    processLoadedSliceIfReady();
}

/**
 * Starts the processing of the loaded slice if the previous slice is done. Never waits: this
 * slot can run inside the event loop of a pending insert (DBContentDataEngine::insert waits
 * for running loads), and waiting here for the processing, which itself waits for that
 * insert, deadlocks. If not ready, processingDoneSlot() or writeDoneSlot() calls it again.
 */
void ReconstructorTask::processLoadedSliceIfReady()
{
    if (cancelled_)
        return;

    if (!loading_slice_ || !loading_slice_->loading_done_)
        return; // nothing loaded yet

    // check if not already processing
    if (currentReconstructor()->processing() || processing_data_slice_)
    {
        logdbg << "waiting on reconst processing "
               << currentReconstructor()->processing()
               << " data slice proc " << processing_data_slice_;
        return;
    }

    // a slice without data is marked processed at once, which needs the current write to end
    if (!loading_slice_->has_data_ && writing_slice_)
    {
        logdbg << "waiting on writing slice";
        return;
    }

    bool last_slice = loading_slice_->is_last_slice_;

    loginf << "calling process";

    // queued: on the modal dialog setValue() processes events, a queued processLoadedSliceIfReady()
    // would run nested in this half-done transition and load the next slice twice;
    // the slice index is passed, the slot runs after the increment below
    QMetaObject::invokeMethod(this, "updateProgressSlot", Qt::QueuedConnection,
                              Q_ARG(const QString&, "Processing Slice"),
                              Q_ARG(bool, true),
                              Q_ARG(int, (int)current_slice_idx_));
    ++current_slice_idx_;

    traced_assert(!processing_data_slice_);

    if (!loading_slice_)
    {
        logwrn << "no loading_slice_, cancelled_ " << cancelled_;
        return;
    }

    loginf << "processing first slice "
           << !loading_slice_->first_slice_
           << " remove ts " << Time::toString(loading_slice_->remove_before_time_);

    if (!loading_slice_->has_data_)
    {
        loginf << "empty buffer after load at ("
               << Time::toString(loading_slice_->slice_begin_);
    }

    processDataSlice();

    traced_assert(!loading_slice_);
    
    //PWa: could already be moved away from processing slice (e.g. if data empty)
    //traced_assert(processing_data_slice_);

    if (cancelled_)
        return;

    if (!last_slice) // do next load
    {
        loginf << "loading next slice";

        if (cancelled_)
            return;

        // the previous slice load must be finished, the engine's wait for a running load
        // processes events and the old load's done slot would fill the new slice
        traced_assert(!manager().dbContentManager().dataEngine().isLoading());

        loadDataSlice();
    }
}

void ReconstructorTask::processDataSlice()
{
    loginf;

    if (cancelled_)
        return;

    traced_assert(loading_slice_);
    traced_assert(!processing_slice_);

    processing_slice_ = std::move(loading_slice_);

    traced_assert(!processing_data_slice_);

    processing_data_slice_ = true;

    logdbg << "processing first slice "
           << !processing_slice_->first_slice_
           << " remove ts " << Time::toString(processing_slice_->remove_before_time_);

    traced_assert(processing_slice_);

    logdbg << "processing2 first slice "
           << !processing_slice_->first_slice_
           << " remove ts " << Time::toString(processing_slice_->remove_before_time_);

    if (processing_slice_->has_data_)
    {
        for (auto& buf_it : processing_slice_->data_)
        {
            loginf << buf_it.first << " size " << buf_it.second->size() 
            << " num prop " << buf_it.second->properties().size();
        }

        process_future_ = std::async(std::launch::async, [&] {
            try
            {
                logdbg << "async process";

                logdbg << "async processing first slice "
                    << !processing_slice_->first_slice_
                    << " remove ts " << Time::toString(processing_slice_->remove_before_time_);

                traced_assert(!currentReconstructor()->processing());
                currentReconstructor()->processSlice();

                // wait for previous writing done
                while (writing_slice_ && !cancelled_)
                    QThread::msleep(1);

                logdbg << "done";

                QMetaObject::invokeMethod(this, "processingDoneSlot", Qt::QueuedConnection);
            }
            catch (std::exception& e)
            {
                loginf << "processing slice threw exception '" << e.what() << "'";
                traced_assert(false);
            }
        });
    }
    else
    {
        logdbg << "empty buffer at ("
               << Time::toString(processing_slice_->slice_begin_);

        //no data no processing => immediately mark as done
        processing_slice_->processing_done_ = true;

        //no current write, guaranteed by processLoadedSliceIfReady()
        traced_assert(!writing_slice_);

        //directly skip to processing done
        processingDoneSlot();
    }
}

void ReconstructorTask::processingDoneSlot()
{
    loginf;

    if (cancelled_)
    {
        processing_data_slice_ = false;
        processing_slice_ = nullptr;

        return;
    }

    //!processDataSlice() gurantees that no writing slice is currently process!

    // processing done
    traced_assert(processing_slice_->processing_done_);
    traced_assert(processing_data_slice_);
    traced_assert(processing_slice_);
    traced_assert(!writing_slice_);

    processing_data_slice_ = false;

    traced_assert(!writing_slice_);
    writing_slice_ = std::move(processing_slice_);

    writeDataSlice(); // starts the async jobs

    // a loaded slice may wait for the processing to end, queued so it never runs inside a wait
    QMetaObject::invokeMethod(this, [ this ] { processLoadedSliceIfReady(); }, Qt::QueuedConnection);
}

void ReconstructorTask::writeDataSlice()
{
    loginf;

    traced_assert(writing_slice_);

    DBContentManager& dbcontent_man = manager().dbContentManager();

    if (skip_reference_data_writing_)
    {
        //directly invoke writeDoneSlot()
        writeDoneSlot();
        return;
    }

    auto initWriteIfNeeded = [ & ] ()
    {
        if (!write_initialized_)
        {
            //wire needed write connection(s)
            // must be queued: insertDoneSignal is emitted in DBContentManager::finishInserting()
            // before the min/max timestamps/positions are computed and set as DB properties.
            // A direct connection would run writeDoneSlot (and on the last slice
            // endReconstruction with saveProperties) on stale values.
            connect(&dbcontent_man, &DBContentManager::insertDoneSignal,
                    this, &ReconstructorTask::writeDoneSlot, Qt::QueuedConnection);

            write_initialized_ = true;
        }
    };

    if (writing_slice_->has_data_)
    {
        //current slice has data => write current slice data
        initWriteIfNeeded();

        for (auto& buf_it : writing_slice_->assoc_data_)
        {
            if (!buf_it.second)
                continue;

            logdbg << "association dbcontent " << buf_it.first;

            DBContent& dbcontent = dbcontent_man.dbContent(buf_it.first);

            dbcontent.updateData(
                dbcontent_man.metaVariable(dbcontent_vars::meta_var_rec_num_.name()).getFor(buf_it.first), buf_it.second);
        }

        loginf << "references dbcontent slice idx " << writing_slice_->slice_count_;

        // the calculated variables, X/Y StdDev Max
        dbContent::CalculationPlan::create(dbcontent_man)->run(writing_slice_->reftraj_data_);

        dbcontent_man.insertData(writing_slice_->reftraj_data_);
    }
    else if (last_slice_ && last_slice_->has_data_)
    {
        //current slice has no data but last slice has unwritten glue data => write last slice's glue data
        initWriteIfNeeded();

        for (auto& buf_it : last_slice_->assoc_data_glue_)
        {
            if (!buf_it.second)
                continue;

            logdbg << "association dbcontent (overlap)" << buf_it.first;

            DBContent& dbcontent = dbcontent_man.dbContent(buf_it.first);

            dbcontent.updateData(
                dbcontent_man.metaVariable(dbcontent_vars::meta_var_rec_num_.name()).getFor(buf_it.first), buf_it.second);
        }

        loginf << "references dbcontent (overlap) slice idx " << last_slice_->slice_count_;

        dbContent::CalculationPlan::create(dbcontent_man)->run(last_slice_->reftraj_data_glue_);

        dbcontent_man.insertData(last_slice_->reftraj_data_glue_);
    }
    else
    {
        //no data to write => directly invoke writeDoneSlot()
        writeDoneSlot();
    }
}

void ReconstructorTask::writeDoneSlot()
{
    loginf << "last " << writing_slice_->is_last_slice_;

    traced_assert(writing_slice_);
    writing_slice_->write_done_ = true; // note: also set if write is skipped

    if (cancelled_)
    {
        writing_slice_ = nullptr;
        return;
    }

    //move to last slice
    last_slice_ = std::move(writing_slice_);

    //clear unneeded data
    last_slice_->data_.clear();
    last_slice_->assoc_data_.clear();
    last_slice_->reftraj_data_.clear();

    loginf << "is last = " << last_slice_->is_last_slice_;

    bool was_last = last_slice_->is_last_slice_;

    if (was_last)
    {
        last_slice_.reset();

        endReconstruction();
    }

    // release unused memory
    Utils::System::trimMemory();

    // a loaded slice without data may wait for this write to end
    if (!was_last)
        QMetaObject::invokeMethod(this, [ this ] { processLoadedSliceIfReady(); }, Qt::QueuedConnection);

    // doneSignal must mean "all cleanup is complete" so that the RT-command
    // gating on it (RTCommandReconstructReferences) doesn't release the
    // next command before this slot's tail (malloc_trim, etc.) has run.
    // The dialog-cancel path in non-interactive mode used to emit it from
    // runCancelledSlot's early-return, which fires synchronously inside
    // endReconstruction's progress_dialog_->close() above - that put the
    // signal BEFORE malloc_trim. Now the normal-completion path emits it
    // here; the early-return below no longer emits.
    if (was_last)
        emit doneSignal();
}

void ReconstructorTask::endReconstruction()
{
    loginf << "ending reconstruction...";

    DBContentManager& dbcontent_man = manager().dbContentManager();

    disconnect(&dbcontent_man, &DBContentManager::insertDoneSignal,
               this, &ReconstructorTask::writeDoneSlot);

    // run-end analysis (e.g. dubious reference detection) - must happen before
    // saveTargets() (feeds target info) and before reset() below (wipes state)
    currentReconstructor()->finalizeAnalysis();

    currentReconstructor()->saveTargets();

    currentReconstructor()->finalizePersistence();

    manager().dbContextManager().saveCountsToDB();
    manager().dbInterface().saveProperties();

    done_ = true;

    traced_assert(progress_dialog_);
    progress_dialog_->setCancelButtonText("OK");

    updateProgressSlot("Reference Calculation Done", true);

    if (debug_settings_.debug_)
    {
        //write some additional stuff before saving
        if (currentReconstructor())
            currentReconstructor()->createAdditionalAnnotations();
        
        //saveDebugViewPoints();
    }

    double time_elapsed_s = Time::partialSeconds(
        boost::posix_time::microsec_clock::local_time() - run_start_time_);

    double time_elapsed_s_after_del = Time::partialSeconds(
        boost::posix_time::microsec_clock::local_time() - run_start_time_after_del_);

    loginf << "done after "
           << String::timeStringFromDouble(time_elapsed_s, false)
           << ", after deletion " << String::timeStringFromDouble(time_elapsed_s_after_del, false);

    loginf << manager().dbInterface().stopPerformanceMetrics().asString();

    manager().logStore().logInfo("Reconstructor") << "done using " << current_reconstructor_str_
                                                 << " after " << String::timeStringFromDouble(time_elapsed_s, false);

    // report: info
    auto& section = manager().currentReport()->getSection("Overview");

    {
        auto& table = section.getTable("Info");
        table.addRow({"End", Time::toString(boost::posix_time::microsec_clock::local_time()), ""});
        table.addRow({"Elapsed", String::timeStringFromDouble(time_elapsed_s, false), ""});
        table.addRow({"Elapsed After Deletion", String::timeStringFromDouble(time_elapsed_s_after_del, false), ""});
        table.addRow({"Number of Targets", manager().dbContentManager().numTargets(), ""});
    }

    // report: assoc counts
    {
        if (!section.hasTable("Data Source Counts"))
            section.addTable("Data Source Counts", 5,
                         {"Data Source", "DBContent", "#Associated", "#Unassocated", "Associated [%]"}, false);

        auto& table = section.getTable("Data Source Counts");

        const auto& counts = currentReconstructor()->assocCounts();

        auto& ctx_man = manager().dbContextManager();
        DBContentManager& dbcont_man = manager().dbContentManager();

        if (counts.size())
        {
            // ds_id -> dbcont id -> cnt

            map<string, string> tmp_rows;

            for (auto& ds_it : counts)
            {
                for (auto& dbcont_it : ds_it.second)
                {
                    unsigned int assoc_cnt = dbcont_it.second.first;
                    unsigned int unassoc_cnt = dbcont_it.second.second;

                    std::string ds_name = ctx_man.dataSource(ds_it.first)->name();
                    std::string dbcont_name = dbcont_man.dbContentWithId(dbcont_it.first);

                    std::string assoc_perc_str;

                    if (assoc_cnt + unassoc_cnt)
                        assoc_perc_str = String::percentToString(
                                              (100.0*assoc_cnt/(float)(assoc_cnt+unassoc_cnt)));
                    else
                        assoc_perc_str = String::percentToString(0);

                    table.addRow({ds_name, dbcont_name, assoc_cnt, unassoc_cnt, assoc_perc_str});
                }
            }
        }
    }

    currentReconstructor()->reset();

    if (!skip_reference_data_writing_)
        manager().dbContentManager().setAssociationsIdentifier("All");

    manager().endTaskResultWriting(true, true);

    if (!allow_user_interactions_)
    {
        //auto-close dialog
        progress_dialog_->close();
    }
}

void ReconstructorTask::sectorsChangedSlot()
{
    used_sectors_.clear();

    if (manager().dbContextManager().sectorsLoaded())
    {
        auto& sectors_layers = manager().dbContextManager().sectorLayers();

        use_sectors_extend_ = sectors_layers.size();

        for (const auto& sect_it : sectors_layers)
            used_sectors_[sect_it->name()] = true;
    }
    else
    {
        use_sectors_extend_ = false;
    }
}

void ReconstructorTask::runCancelledSlot()
{
    loginf << "done_ " << done_;

    traced_assert(progress_dialog_);

    if (done_) // already done, cancel only to close
    {
        //close progress dialog
        progress_dialog_.reset();

        // doneSignal is emitted from writeDoneSlot's tail in this path -
        // not here. Emitting from this slot would fire BEFORE writeDoneSlot
        // completes its malloc_trim, since this slot is reached
        // synchronously via the dialog-close in endReconstruction (which
        // runs inside writeDoneSlot). That race caused std::bad_alloc in
        // the subsequent evaluate RT command (see doc/evaluations.md).
        return;
    }

    progress_dialog_->setLabelText("Cancelling");
    progress_dialog_->setCancelButton(nullptr);
        //close progress dialog
    progress_dialog_.reset();

    currentReconstructor()->cancel();

    cancelled_ = true;

    QMessageBox* msg_box = new QMessageBox(Dialogs::statusDialogParent());

    msg_box->setWindowTitle("Cancelling Reconstruction");
    msg_box->setText("Please wait ...");
    msg_box->setStandardButtons(QMessageBox::NoButton);
    msg_box->setWindowModality(Qt::ApplicationModal);
    // do not steal os focus from other applications when popping up
    msg_box->setAttribute(Qt::WA_ShowWithoutActivating, true);
    msg_box->show();

    Async::waitAndProcessEventsFor(50);

    DBContentManager& dbcontent_man = manager().dbContentManager();

    if (dbcontent_man.dataEngine().isLoading())
        dbcontent_man.dataEngine().cancelLoad();

    disconnect(&dbcontent_man, &DBContentManager::insertDoneSignal,
               this, &ReconstructorTask::writeDoneSlot);

    while (loading_data_ || dbcontent_man.dataEngine().isLoading()
           || processing_data_slice_ || currentReconstructor()->processing()
           || dbcontent_man.insertInProgress())
    {
        logdbg << "waiting, load "
               << (loading_data_ || dbcontent_man.dataEngine().isLoading())
               << " proc " << (processing_data_slice_ || currentReconstructor()->processing())
               << " insert " << dbcontent_man.insertInProgress();

        Async::waitAndProcessEventsFor(500);
    }

    loginf << "all done";

    manager().logStore().logInfo("Reconstructor") << "canceled by user";

    currentReconstructor()->reset();

    load_op_ = nullptr;
    loading_slice_ = nullptr;
    processing_slice_ = nullptr;
    writing_slice_ = nullptr;
    last_slice_ = nullptr;

    done_ = true;
    Utils::System::trimMemory(); // release unused memory

    msg_box->close();
    delete msg_box;

    manager().endTaskResultWriting(false);

    emit doneSignal();
}

bool ReconstructorTask::useDStype(const std::string& ds_type) const
{
    if (!use_dstypes_.contains(ds_type))
        return true;

    return use_dstypes_.at(ds_type);
}

void ReconstructorTask::useDSType(const std::string& ds_type, bool value)
{
    use_dstypes_[ds_type] = value;
}

bool ReconstructorTask::useDataSource(unsigned int ds_id) const
{
    string ds_id_str = to_string(ds_id);

    if (!use_data_sources_.contains(ds_id_str))
        return true;

    return use_data_sources_.at(ds_id_str);
}

void ReconstructorTask::useDataSource(unsigned int ds_id, bool value)
{
    use_data_sources_[to_string(ds_id)] = value;
}

bool ReconstructorTask::useDataSourceLine(unsigned int ds_id, unsigned int line_id) const
{
    string ds_id_str = to_string(ds_id);
    string line_id_str = to_string(line_id);

    if (!use_data_sources_lines_.contains(ds_id_str))
        return true;

    if (!use_data_sources_lines_.at(ds_id_str).contains(line_id_str))
        return true;

    return use_data_sources_lines_.at(ds_id_str).at(line_id_str);
}

void ReconstructorTask::useDataSourceLine(unsigned int ds_id, unsigned int line_id, bool value)
{
    use_data_sources_lines_[to_string(ds_id)][to_string(line_id)] = value;
}

/**
 * Sets the given sensor usage entries, all others keep their current value, e.g.
 * {"use_dstypes": {"RefTraj": false}, "use_data_sources": {"65280": false},
 *  "use_data_sources_lines": {"26649": {"1": false}}}.
 * Notice: the whole override is checked before anything is set, so a failing override changes nothing.
 */
Result ReconstructorTask::overrideSensorUsage(const nlohmann::json& usage)
{
    if (!usage.is_object())
        return Result::failed("JSON object expected");

    const auto& ctx_man         = manager().dbContextManager();
    const auto& ds_type_strings = context::DataSource::dsTypeStrings();

    auto idFromKey = [ & ] (const std::string& key, unsigned int& id)
    {
        if (key.empty() || key.size() > 9 || key.find_first_not_of("0123456789") != std::string::npos)
            return false;

        id = (unsigned int)std::stoul(key);
        return true;
    };

    auto dsIDFromKey = [ & ] (const std::string& key, unsigned int& ds_id)
    {
        return idFromKey(key, ds_id) && ctx_man.hasDataSource(ds_id);
    };

    std::vector<std::pair<std::string, bool>>                 ds_types;
    std::vector<std::pair<unsigned int, bool>>                ds_ids;
    std::vector<std::tuple<unsigned int, unsigned int, bool>> ds_lines;

    // check everything first
    for (const auto& [ key, value ] : usage.items())
    {
        if (!value.is_object())
            return Result::failed("'" + key + "' is no JSON object");

        if (key == "use_dstypes")
        {
            for (const auto& [ ds_type, use ] : value.items())
            {
                if (std::find(ds_type_strings.begin(), ds_type_strings.end(), ds_type) == ds_type_strings.end())
                    return Result::failed("invalid data source type '" + ds_type + "'");
                if (!use.is_boolean())
                    return Result::failed("no boolean for data source type '" + ds_type + "'");

                ds_types.emplace_back(ds_type, use.get<bool>());
            }
        }
        else if (key == "use_data_sources")
        {
            for (const auto& [ ds_id_str, use ] : value.items())
            {
                unsigned int ds_id;
                if (!dsIDFromKey(ds_id_str, ds_id))
                    return Result::failed("invalid data source id '" + ds_id_str + "'");
                if (!use.is_boolean())
                    return Result::failed("no boolean for data source id '" + ds_id_str + "'");

                ds_ids.emplace_back(ds_id, use.get<bool>());
            }
        }
        else if (key == "use_data_sources_lines")
        {
            for (const auto& [ ds_id_str, lines ] : value.items())
            {
                unsigned int ds_id;
                if (!dsIDFromKey(ds_id_str, ds_id))
                    return Result::failed("invalid data source id '" + ds_id_str + "'");
                if (!lines.is_object())
                    return Result::failed("lines of data source id '" + ds_id_str + "' are no JSON object");

                for (const auto& [ line_str, use ] : lines.items())
                {
                    unsigned int line_id;
                    if (!idFromKey(line_str, line_id) || line_id > 3)
                        return Result::failed("invalid line '" + line_str + "' of data source id '" + ds_id_str + "'");
                    if (!use.is_boolean())
                        return Result::failed("no boolean for line '" + line_str + "' of data source id '" + ds_id_str + "'");

                    ds_lines.emplace_back(ds_id, line_id, use.get<bool>());
                }
            }
        }
        else
        {
            return Result::failed("unknown key '" + key + "'");
        }
    }

    // then set the given entries
    for (const auto& [ ds_type, use ] : ds_types)
        useDSType(ds_type, use);

    for (const auto& [ ds_id, use ] : ds_ids)
        useDataSource(ds_id, use);

    for (const auto& [ ds_id, line_id, use ] : ds_lines)
        useDataSourceLine(ds_id, line_id, use);

    return Result::succeeded();
}

std::set<unsigned int> ReconstructorTask::unusedDSIDs() const
{
    std::set<unsigned int> unused_ds = disabledDataSources();

    for (const auto& [ds_id, ds] : manager().dbContextManager().activeContext().dataSources())
    {
        if (unused_ds.count(ds.id()))
            continue;

        if (!useDStype(ds.dsType()) || !useDataSource(ds.id()))
            unused_ds.insert(ds.id());
    }

    return unused_ds;
}

std::map<unsigned int, std::set<unsigned int>> ReconstructorTask::unusedDSIDLines() const
{
    std::set<unsigned int> unused_ds = unusedDSIDs();

    std::map<unsigned int, std::set<unsigned int>> unused_lines;

    for (const auto& [ds_id, ds] : manager().dbContextManager().activeContext().dataSources())
    {
        if (unused_ds.count(ds.id()))
            continue;

        for (unsigned int line_id = 0; line_id < 4; ++line_id)
        {
            if (!useDataSourceLine(ds.id(), line_id))
                unused_lines[ds.id()].insert(line_id);
        }
    }

    return unused_lines;
}

bool ReconstructorTask::useSectorsExtend() const
{
    return use_sectors_extend_;
}

void ReconstructorTask::useSectorsExtend(bool value)
{
    use_sectors_extend_ = value;
}

const std::map<std::string, bool>& ReconstructorTask::usedSectors() const
{
    return used_sectors_;
}

void ReconstructorTask::useSector(const std::string& sector_name, bool value)
{
    used_sectors_[sector_name] = value;
}

ReconstructorBase::DataSlice& ReconstructorTask::processingSlice()
{
    traced_assert(processing_slice_);
    return *processing_slice_;
}

const ReconstructorBase::DataSlice& ReconstructorTask::processingSlice() const
{
    traced_assert(processing_slice_);
    return *processing_slice_;
}

std::unique_ptr<ViewPointGenVP> ReconstructorTask::getDebugViewpoint(const std::string& name, const std::string& type) const
{
    return std::make_unique<ViewPointGenVP>(name, 0, type);
}

std::unique_ptr<ViewPointGenVP> ReconstructorTask::getDebugViewpointWithData(const std::string& name, const std::string& type) const
{
    auto vp = getDebugViewpoint(name, type);
    vp->enableDataLoading();

    return vp;
}

std::unique_ptr<ViewPointGenVP> ReconstructorTask::getDebugViewpointForUTN(std::uint64_t utn, const std::string& name_prefix) const
{
    string name;

    if (name_prefix.size())
        name = name_prefix + " UTN " + std::to_string(utn);
    else
        name = "UTN " + std::to_string(utn);

    auto vp = getDebugViewpoint(name, "UTN");

    vp->enableDataLoading().filters().addFilter(std::unique_ptr<ViewPointGenFilterUTN>(new ViewPointGenFilterUTN(utn)));

    return vp;
}

// ViewPointGenAnnotation* ReconstructorTask::getDebugAnnotationForUTNSlice(unsigned long utn, size_t slice_idx) const
// {
//     auto vp = getDebugViewpointForUTN(utn);

//     return vp->annotations().getOrCreateAnnotation("Slice " + std::to_string(slice_idx));
// }

// void ReconstructorTask::saveDebugViewPoints()
// {
//     loginf;

//     manager().viewManager().clearViewPoints();

//     std::vector <nlohmann::json> view_points;

//     for (auto& vp_it : debug_viewpoints_)
//     {
//         nlohmann::json j;
//         vp_it.second->toJSON(j);

//         view_points.emplace_back(j);
//     }

//     manager().viewManager().addViewPoints(view_points);

//     debug_viewpoints_.clear();
// }

bool ReconstructorTask::skipReferenceDataWriting() const
{
    return skip_reference_data_writing_;
}

void ReconstructorTask::skipReferenceDataWriting(bool value)
{
    skip_reference_data_writing_ = value;
}

Result ReconstructorTask::applyJSONParameters(const nlohmann::json& params_json)
{
    nlohmann::json params = params_json;

    auto& settings = currentReconstructor()->settings();

    if (params.contains("data_timestamp_min"))
    {
        settings.data_timestamp_min = Utils::Time::fromString(
            params.at("data_timestamp_min").get<std::string>());
        params.erase("data_timestamp_min");

        loginf << "data timeframe min " << Utils::Time::toString(settings.data_timestamp_min);
    }

    if (params.contains("data_timestamp_max"))
    {
        settings.data_timestamp_max = Utils::Time::fromString(
            params.at("data_timestamp_max").get<std::string>());
        params.erase("data_timestamp_max");

        loginf << "data timeframe max " << Utils::Time::toString(settings.data_timestamp_max);
    }

    if (params.empty())
        return Result::succeeded();

    return Configurable::applyJSONParameters(params);
}

void ReconstructorTask::deleteCalculatedReferences() // called in async
{
    loginf << "delete_all_calc_reftraj "
           << currentReconstructor()->settings().delete_all_calc_reftraj;

    DBContentManager& dbcontent_man = manager().dbContentManager();

    loginf << "deleting";

    if (currentReconstructor()->settings().delete_all_calc_reftraj)
        dbcontent_man.dbContent("RefTraj").deleteDBContentData(
            currentReconstructor()->settings().ds_sac, 
            currentReconstructor()->settings().ds_sic);
    else
        dbcontent_man.dbContent("RefTraj").deleteDBContentData(
            currentReconstructor()->settings().ds_sac, 
            currentReconstructor()->settings().ds_sic,
            currentReconstructor()->settings().ds_line);

    loginf << "waiting on delete";

    while (dbcontent_man.dbContent("RefTraj").isDeleting())
    {
        QMetaObject::invokeMethod(this, "updateProgressSlot", Qt::QueuedConnection,
                                  Q_ARG(const QString&, "Deleting Previous References"),
                                  Q_ARG(bool, false));
        QThread::msleep(1000);
    }

    auto& ctx_man_del = manager().dbContextManager();

    unsigned int ds_id = Number::dsIdFrom(currentReconstructor()->settings().ds_sac,
                                          currentReconstructor()->settings().ds_sic);

    // clear counts
    if (ctx_man_del.hasDataSource(ds_id))
    {
        if (currentReconstructor()->settings().delete_all_calc_reftraj)
            ctx_man_del.clearInsertedCounts(ds_id, "RefTraj");
        else
            ctx_man_del.clearInsertedCounts(ds_id, "RefTraj",
                {currentReconstructor()->settings().ds_line});
    }

    // emit done in run

    loginf << "done";
}

void ReconstructorTask::showDialog()
{
    ReconstructorTaskDialog dlg(*this, QApplication::activeWindow());
    if (dlg.exec() == QDialog::Rejected)
        return;

    traced_assert(canRun());
    run();
}

