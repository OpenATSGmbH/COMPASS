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

#include "viewmanager.h"
#include "iviewui.h"
#include "loadcontroller.h"
#include "livecontroller.h"
#include "appstate.h"
#include "appui.h"
#include "jobmanager.h"
#include "licensemanager.h"
#include "buffer.h"
#include "logger.h"
#include "stringconv.h"
#include "viewpoint.h"
#include "viewabledataconfig.h"
#include "dbinterface.h"
#include "viewpointstablemodel.h"
#include "viewpointsfilterproxymodel.h"
#include "filtermanager.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataset.h"
#include "dbcontent/loadoperation.h"
#include "dbcontent/livedatafeed.h"
#include "dbcontent/dbcontentdataengine.h"
#include "db_context_manager.h"
#include "dbcontent/loadrequest.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/variable/variable.h"
#include "timeconv.h"
#include "number.h"
#include "async.h"
#include "viewpoint_commands.h"
#include "rtcommand_registry.h"

#include "global.h"

#include "json.hpp"

#include <QMetaType>
#include <QCoreApplication>
#include <QEventLoop>
#include <QScopedValueRollback>


#include "duckdbinstance.h"
#include "system.h"

#include "traced_assert.h"

using namespace Utils;
using namespace nlohmann;
using namespace std;

namespace
{
    // Pump only the events that are safe during loading dispatch:
    //   paint / timer / WM-ping replies (so the WM does not flag us as unresponsive).
    // Excluded:
    //   user input  - modal dialog already blocks it; double-belt against any non-modal load path.
    //   sockets     - keeps RT command TCP from firing a second load mid-dispatch.
    inline void pumpLoadingEvents()
    {
        QCoreApplication::processEvents(
            QEventLoop::ExcludeUserInputEvents | QEventLoop::ExcludeSocketNotifiers);
    }
}

/**
*/
ViewManager::ViewManager(nlohmann::json& config,
                         Configurable& parent,
                         AppState& app_state,
                         DBContentManager& dbcont_man)
    : Configurable(config, &parent), app_state_(app_state), dbcont_man_(dbcont_man)
{
    logdbg;

    qRegisterMetaType<ViewPoint*>("ViewPoint*");

    init_view_point_commands(rtcommand::RTCommandRegistry::instance(), *this);

    registerParameter("automatic_reload", &config_.automatic_reload, Config().automatic_reload);
    registerParameter("automatic_redraw", &config_.automatic_redraw, Config().automatic_redraw);

    load_controller_.reset(new LoadController(*this));
    live_controller_.reset(new LiveController(*this));

    connect(live_controller_.get(), &LiveController::overloadCheckedSignal,
            this, &ViewManager::liveOverloadCheckedSignal);
}

/**
 * Sets the peer managers, called by the composition root right after all managers were created.
 */
void ViewManager::setManagers(FilterManager& filter_manager,
                              DBInterface& db_interface,
                              context::DBContextManager& ctx_man,
                              JobManager& job_manager,
                              LicenseManager& license_manager,
                              ProjectionManager& projection_manager)
{
    filter_manager_  = &filter_manager;
    db_interface_    = &db_interface;
    ctx_man_         = &ctx_man;
    job_manager_     = &job_manager;
    license_manager_ = &license_manager;
    projection_manager_ = &projection_manager;
}

/**
 * Notice: the main window and the live import backlog function are set later and not checked.
 */
bool ViewManager::checkWired() const
{
    return filter_manager_  &&
           db_interface_    &&
           ctx_man_         &&
           job_manager_     &&
           license_manager_ &&
           projection_manager_;
}

/**
 */
FilterManager& ViewManager::filterManager()
{
    traced_assert(filter_manager_);
    return *filter_manager_;
}

/**
 */
DBInterface& ViewManager::dbInterface()
{
    traced_assert(db_interface_);
    return *db_interface_;
}

/**
 */
ProjectionManager& ViewManager::projectionManager()
{
    traced_assert(projection_manager_);
    return *projection_manager_;
}

/**
 */
context::DBContextManager& ViewManager::dbContextManager()
{
    traced_assert(ctx_man_);
    return *ctx_man_;
}

/**
 */
JobManager& ViewManager::jobManager()
{
    traced_assert(job_manager_);
    return *job_manager_;
}

/**
 */
LicenseManager& ViewManager::licenseManager()
{
    traced_assert(license_manager_);
    return *license_manager_;
}

/**
 */
unsigned int ViewManager::liveImportBacklogSize() const
{
    traced_assert(live_import_backlog_size_func_);
    return live_import_backlog_size_func_();
}

/**
 * Initializes the data part, also without a UI.
*/
void ViewManager::init()
{
    logdbg;

    traced_assert(!initialized_);

    // app mode switches: connected by the composition root (CompassRoot::connectManagers())

    FilterManager& filter_man = filterManager();

    connect (this, &ViewManager::showViewPointSignal, &filter_man, &FilterManager::showViewPointSlot);
    connect (this, &ViewManager::unshowViewPointSignal, &filter_man, &FilterManager::unshowViewPointSlot);

    // view points: loaded on database open, sorted by id until the view points widget changes it
    view_points_model_.reset(new ViewPointsTableModel(*this));

    view_points_proxy_model_.reset(new ViewPointsFilterProxyModel(view_points_model_->typeColumn(),
                                                                  view_points_model_->statusColumn()));
    view_points_proxy_model_->setSourceModel(view_points_model_.get());
    view_points_proxy_model_->sort(0, Qt::AscendingOrder);

    initialized_ = true;
}

/**
 * Installs the views (once) and creates the stored UI children through them: view containers with their views,
 * view windows, the view points report generator.
*/
void ViewManager::setViewUI(IViewUI* view_ui)
{
    logdbg;

    traced_assert(initialized_);
    traced_assert(view_ui);
    traced_assert(!view_ui_);

    view_ui_ = view_ui;

    createSubConfigurables();
}

/**
*/
void ViewManager::addUIChild(const std::string& class_name,
                             const std::string& instance_name,
                             const nlohmann::json& config)
{
    traced_assert(view_ui_);

    auto& entry = ensureSubConfig(class_name, instance_name);

    if (!config.is_null())
        entry = config;

    createSubConfigurable(entry);
}

/**
*/
void ViewManager::close()
{
    logdbg;

    initialized_ = false;

    // the views ask the other managers while they are torn down => before those go
    if (view_ui_)
        view_ui_->close();

    view_ui_ = nullptr;

    logdbg << "done";
}

/**
*/
ViewManager::~ViewManager()
{
    logdbg;

    traced_assert(!initialized_);
}

/**
 * Notice: the UI children are created and owned by the view UI, this stays their configuration parent.
 * Without a view UI (headless) they are skipped and their configuration stays stored.
*/
GenerateResult ViewManager::generateSubConfigurable_impl(nlohmann::json& child_json)
{
    const auto& class_name = Configuration::getClassName(child_json);

    logdbg << "class_name " << class_name << " instance_name " << Configuration::getInstanceName(child_json);

    if (class_name != "ViewContainer" &&
        class_name != "ViewContainerWidget" &&
        class_name != "ViewPointsReportGenerator")
    {
        return GenerateResult::Unknown;
    }

    if (!view_ui_)
        return GenerateResult::Skipped;

    // pass creation to ui
    // @TODO: move into sub-configurable
    return view_ui_->createChild(child_json);
}

/**
 * Creates the default main container and report generator if none are stored (only with a view UI, see setViewUI()).
 * Notice: a stored view window counts as container, as it has its own.
*/
void ViewManager::checkSubConfigurables()
{
    if (!view_ui_)
        return;

    if (!hasStoredSubConfig("ViewContainer") && !hasStoredSubConfig("ViewContainerWidget"))
        createSubConfigurableFromConfig("ViewContainer", "ViewContainer0");

    if (!hasStoredSubConfig("ViewPointsReportGenerator"))
        createSubConfigurableFromConfig("ViewPointsReportGenerator", "ViewPointsReportGenerator0");
}

/**
*/
bool ViewManager::hasStoredSubConfig(const std::string& class_name) const
{
    const auto& storage = getConfiguration().subConfigStorage();

    auto it = storage.find(class_name);

    return it != storage.end() && !it->second.empty();
}

/**
*/
void ViewManager::enableStoredReadSets()
{
    loginf;

    for (const auto& cont_it : dbcont_man_)
    {
        logdbg << "stored readset for '" << cont_it.first << "'";
        tmp_stored_readset_[cont_it.first] = getReadSet(cont_it.first);
    }

    use_tmp_stored_readset_ = true;
}

/**
*/
void ViewManager::disableStoredReadSets()
{
    loginf;

    use_tmp_stored_readset_ = false;
    tmp_stored_readset_.clear();
}

/**
*/
dbContent::VariableSet ViewManager::getReadSet(const std::string& dbcontent_name)
{
    if (use_tmp_stored_readset_)
    {
        logdbg << "stored readset for '" << dbcontent_name << "'";
        traced_assert(tmp_stored_readset_.count(dbcontent_name));
        return tmp_stored_readset_.at(dbcontent_name);
    }

    if (!view_ui_)
        return {};

    return view_ui_->readSet(dbcontent_name);
}

/**
*/
ViewPointsTableModel& ViewManager::viewPointsModel()
{
    traced_assert(view_points_model_);
    return *view_points_model_;
}

/**
*/
ViewPointsFilterProxyModel& ViewManager::viewPointsProxyModel()
{
    traced_assert(view_points_proxy_model_);
    return *view_points_proxy_model_;
}

/**
*/
std::vector<unsigned int> ViewManager::viewPoints() const
{
    traced_assert(view_points_model_);

    std::vector<unsigned int> data;

    for (auto& vp_it : view_points_model_->viewPoints())
        data.push_back(vp_it.id());

    return data;
}

/**
 * Notice: the view points as shown in the view points table, i.e. after its type / status filter and sorting.
*/
std::vector<unsigned int> ViewManager::viewedViewPoints() const
{
    traced_assert(view_points_model_);
    traced_assert(view_points_proxy_model_);

    std::vector<unsigned int> data;

    QModelIndex index = view_points_proxy_model_->index(0, 0);

    while (index.isValid())
    {
        loginf << "row " << index.row();

        auto const source_index = view_points_proxy_model_->mapToSource(index);
        traced_assert(source_index.isValid());

        unsigned int id = view_points_model_->getIdOf(source_index);

        loginf << "id " << id;

        data.push_back(id);

        index = view_points_proxy_model_->index(index.row()+1, 0);
    }

    return data;
}

/**
*/
std::pair<bool, std::string> ViewManager::loadViewPoints(nlohmann::json json_obj)
{
    try
    {
        //check if valid JSON
        std::string err;
        bool json_ok = ViewPoint::isValidJSON(json_obj, "", &err, true);
        if (!json_ok)
            return std::make_pair(false, err);

        DBInterface& db_interface = dbInterface();

        //delete existing viewpoints
        if (db_interface.existsViewPointsTable() && db_interface.viewPoints().size())
            db_interface.deleteAllViewPoints();

        traced_assert(json_obj.contains(ViewPointKeys::VP_COLLECTION_ARRAY_KEY));
        
        //add new ones
        json& view_points = json_obj.at(ViewPointKeys::VP_COLLECTION_ARRAY_KEY);
        traced_assert(view_points.size());

        unsigned int id;
        for (auto& vp_it : view_points.get<json::array_t>())
        {
            traced_assert(vp_it.contains(ViewPointKeys::VP_ID_KEY));

            id = vp_it.at(ViewPointKeys::VP_ID_KEY);

            if (!vp_it.contains(ViewPointKeys::VP_STATUS_KEY))
                vp_it[ViewPointKeys::VP_STATUS_KEY] = "open";

            db_interface.setViewPoint(id, vp_it.dump());
        }

        //reload viewpoints
        traced_assert(view_points_model_);
        view_points_model_->clearViewPoints();
        view_points_model_->loadViewPoints();

        loginf << "imported " << std::to_string(view_points.size()) << " view points";
    }
    catch (const std::exception& ex)
    {
        return std::make_pair(false, ex.what());
    }
    catch (...)
    {
        return std::make_pair(false, "unknown error");
    }
    
    return std::make_pair(true, "");  
}

/**
*/
void ViewManager::clearViewPoints()
{
    DBInterface& db_interface = dbInterface();

            //delete existing viewpoints
    if (db_interface.existsViewPointsTable() && db_interface.viewPoints().size())
        db_interface.deleteAllViewPoints();

    traced_assert(view_points_model_);
    view_points_model_->clearViewPoints();
}

/**
 * Notice: the model writes them to the database.
*/
void ViewManager::addViewPoints(const std::vector <nlohmann::json>& viewpoints)
{
    traced_assert(view_points_model_);
    view_points_model_->addViewPoints(viewpoints);
}

/**
*/
void ViewManager::setCurrentViewPoint (ViewableDataConfig* viewable,
                                       bool load_blocking,
                                       bool open_view_deck)
{
    if (current_viewable_)
        unsetCurrentViewPoint();

    current_viewable_ = viewable;

    view_point_data_selected_ = false;

    logdbg << "setting current view point data: '"
    << viewable->data().dump(4) << "'";

    emit showViewPointSignal(current_viewable_);

    // after every view consumed the view point: the view UI brings compatible views to the front
    emit viewPointShownSignal(current_viewable_, open_view_deck);

    reload(load_blocking);
}

/**
*/
void ViewManager::setCurrentViewPoint (std::shared_ptr<ViewableDataConfig> viewable,
                                       bool load_blocking,
                                       bool open_view_deck)
{
    traced_assert(viewable);

    // Assigned only after the raw overload ran: that one starts with
    // unsetCurrentViewPoint(), which would immediately release the reference
    // again. The by-value parameter keeps the viewable alive meanwhile, which
    // also covers a blocking load completing inside the call.
    setCurrentViewPoint(viewable.get(), load_blocking, open_view_deck);

    current_viewable_owned_ = std::move(viewable);
}

/**
*/
void ViewManager::unsetCurrentViewPoint ()
{
    if (current_viewable_)
    {
        emit unshowViewPointSignal(current_viewable_);

        current_viewable_ = nullptr;

        // released last: the views drop their pointer in the signal above
        current_viewable_owned_.reset();

        view_point_data_selected_ = false;
    }
}

/**
*/
void ViewManager::doViewPointAfterLoad ()
{
    logdbg;

    if (!current_viewable_)
    {
        logdbg << "no viewable";
        return; // nothing to do
    }

    if (view_point_data_selected_)
    {
        logdbg << "data already selected";
        return; // already done, this is a re-load
    }

    const json* load_data = view_point_load::loadData(current_viewable_->data());

    if (!load_data)
    {
        logdbg << "view point loads no data";
        return;
    }

    const json& data = *load_data;

    logdbg << "data '" << data.dump(4) << "'";

    bool vp_contains_timestamp = data.contains(ViewPointKeys::VP_TIMESTAMP_KEY);
    boost::posix_time::ptime vp_timestamp;
    bool vp_contains_time_window = data.contains(ViewPointKeys::VP_TIME_WIN_KEY);
    float vp_time_window;
    boost::posix_time::ptime vp_ts_min, vp_ts_max;

    if (!vp_contains_timestamp)
    {
        loginf << "no time given";
        return; // nothing to do
    }
    else
    {
        traced_assert(data.at(ViewPointKeys::VP_TIMESTAMP_KEY).is_string());
        vp_timestamp = Time::fromString(data.at(ViewPointKeys::VP_TIMESTAMP_KEY));

        loginf << "time " << Time::toString(vp_timestamp);
    }

    if (vp_contains_time_window)
    {
        traced_assert(data.at(ViewPointKeys::VP_TIME_WIN_KEY).is_number());
        vp_time_window = data.at(ViewPointKeys::VP_TIME_WIN_KEY);
        vp_ts_min = vp_timestamp - Time::partialSeconds(vp_time_window / 2.0);
        vp_ts_max = vp_timestamp + Time::partialSeconds(vp_time_window / 2.0);

        loginf << "time window min " << Time::toString(vp_ts_min)
               << " max " << Time::toString(vp_ts_max);
    }

    DBContentManager& dbcont_man = dbcont_man_;

    bool selection_changed = false;
    for (auto& dbcont_it : dbcont_man)
    {
        std::string dbcontent_name = dbcont_it.first;

        if (!dbcont_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_timestamp_))
        {
            logerr << "required variables missing in " << dbcontent_name;
            continue;
        }

        const dbContent::Variable& ts_var = dbcont_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_timestamp_);

        if (currentBuffers().count(dbcont_it.first))
        {
            std::shared_ptr<Buffer> buffer = currentBuffers().at(dbcont_it.first);

            traced_assert(buffer->has<bool>(dbcontent_vars::selected_var_.name()));
            NullableVector<bool>& selected_vec = buffer->get<bool>(dbcontent_vars::selected_var_.name());

            traced_assert(buffer->has<boost::posix_time::ptime>(ts_var.name()));
            NullableVector<boost::posix_time::ptime>& tods = buffer->get<boost::posix_time::ptime>(ts_var.name());

            unsigned int buffer_size = buffer->size();

            bool ts_null;
            boost::posix_time::ptime timestamp;

            for (unsigned int cnt =0; cnt < buffer_size; ++cnt)
            {
                ts_null = tods.isNull(cnt);

                if (ts_null)
                    continue; // nothing to do

                timestamp = tods.get(cnt);

                if (vp_contains_time_window)
                {
                    if (timestamp >= vp_ts_min && timestamp <= vp_ts_max)
                    {
                        selected_vec.set(cnt, true);
                        selection_changed = true;

                        logdbg << "time " << timestamp << " selected ";
                    }
                }
                else if (vp_contains_timestamp && timestamp == vp_timestamp)
                {
                    selected_vec.set(cnt, true);
                    selection_changed = true;
                }
            }
        }
    }

    view_point_data_selected_ = true;

    if (selection_changed)
    {
        loginf << "selection changed";
        emit selectionChangedSignal();
    }
}

/**
*/
void ViewManager::selectTimeWindow(boost::posix_time::ptime ts_min, boost::posix_time::ptime ts_max)
{
    loginf << "ts_min " << ts_min << " ts_max " << ts_max;

    DBContentManager& dbcont_man = dbcont_man_;

    bool selection_changed = false;
    for (auto& dbcont_it : dbcont_man)
    {
        std::string dbcontent_name = dbcont_it.first;

        if (!dbcont_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_timestamp_))
        {
            logerr << "required variables missing, quitting";
            continue;
        }

        const dbContent::Variable& ts_var = dbcont_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_timestamp_);

        if (currentBuffers().count(dbcont_it.first))
        {
            std::shared_ptr<Buffer> buffer = currentBuffers().at(dbcont_it.first);

            traced_assert(buffer->has<bool>(dbcontent_vars::selected_var_.name()));
            NullableVector<bool>& selected_vec = buffer->get<bool>(dbcontent_vars::selected_var_.name());

            traced_assert(buffer->has<boost::posix_time::ptime>(ts_var.name()));
            NullableVector<boost::posix_time::ptime>& ts_vec = buffer->get<boost::posix_time::ptime>(ts_var.name());

            unsigned int buffer_size = buffer->size();

            bool tod_null;
            boost::posix_time::ptime timestamp;

            for (unsigned int cnt =0; cnt < buffer_size; ++cnt)
            {
                tod_null = ts_vec.isNull(cnt);

                if (tod_null)
                    continue; // nothing to do

                timestamp = ts_vec.get(cnt);

                if (timestamp >= ts_min && timestamp <= ts_max)
                {
                    selected_vec.set(cnt, true);
                    selection_changed = true;

                    logdbg << "time " << timestamp << " selected ";

                }
            }
        }
    }

    view_point_data_selected_ = true;

    if (selection_changed)
    {
        loginf << "selection changed";
        emit selectionChangedSignal();
    }
}

bool ViewManager::isProcessingData() const
{
    return processing_data_;
}

/**
 */
bool ViewManager::hasPendingViewProcessing() const
{
    return view_ui_ && view_ui_->hasPendingProcessing();
}

void ViewManager::setLoadDialogsSuppressed(bool suppressed)
{
    traced_assert(load_controller_);
    load_controller_->setDialogsSuppressed(suppressed);
}

/**
*/
bool ViewManager::isInitialized() const
{
    return initialized_;
}

/**
*/
void ViewManager::clearDataInViews()
{
    if (view_ui_)
        view_ui_->clearData();
}

/**
*/
unsigned int ViewManager::numViews() const
{
    return view_ui_ ? view_ui_->numViews() : 0;
}

/**
 * A removed view can no longer report its processing finished => re-evaluates a deferred done edge waiting on it.
*/
void ViewManager::viewRemoved()
{
    if (loading_done_deferred_)
        viewProcessingFinished(false);
}

/**
*/
void ViewManager::selectionChangedSlot()
{
    loginf;
    emit selectionChangedSignal();
}

/**
*/
void ViewManager::databaseOpenedSlot()
{
    loginf;

    if (view_ui_)
        view_ui_->databaseOpened();

    traced_assert(view_points_model_);
    view_points_model_->clearViewPoints();
    view_points_model_->loadViewPoints();

    emit databaseOpenedSignal();
}

/**
*/
void ViewManager::databaseClosedSlot()
{
    loginf;

    unsetCurrentViewPoint();

    // drop the displayed data set: it belongs to the DB being closed, and currentBuffers()
    // would keep handing it out. Cancels a still-running load (see setCurrentSource).
    setCurrentSource(nullptr);
    clearSelectedRecNums(); // rec nums of the closed DB must not carry into the next one

    clearDataInViews();

    if (view_ui_)
        view_ui_->databaseClosed();

    traced_assert(view_points_model_);
    view_points_model_->clearViewPoints();

    emit databaseClosedSignal();
}

/**
*/
void ViewManager::loadingStartedSlot()
{
    if (processing_data_)
    {
        loginf << "re-entry detected (currently in '" << current_dispatch_
               << "'), deferring via queued connection";
        QMetaObject::invokeMethod(this, &ViewManager::loadingStartedSlot, Qt::QueuedConnection);
        return;
    }
    QScopedValueRollback<bool> guard(processing_data_, true);
    QScopedValueRollback<std::string> name_guard(current_dispatch_, "loadingStartedSlot");

    //reset reload flag
    reload_needed_ = false;
    loading_done_dispatched_ = false;
    loading_done_deferred_ = false; // a deferred done of a superseded load is dropped

    // start the load dialog/cursor here (fired off the op's startedSignal, so after the
    // engine's single-op wait - the outgoing load is already cleaned up). Only for an
    // offline/priming LoadOperation; the live feed (fresh entry) raises no dialog.
    if (auto* op = dynamic_cast<LoadOperation*>(current_source_.get()))
        load_controller_->begin(*op);

    loginf << "begin, " << numViews() << " views";

    // also drops the views the view phase of a superseded load still waited on
    if (view_ui_)
        view_ui_->loadingStarted();

    // bookend for external UI/view chrome consumers (owned here, not the manager)
    emit loadingStartedSignal();

    loginf << "end";
}

// driven by the current source's dataChangedSignal. names empty = synthetic
// finalize event (completion handled by loadingDoneSlot). reset true indicates
// all shown info should be re-created.
void ViewManager::sourceDataChangedSlot(const std::vector<std::string>& names, bool reset, bool last)
{
    if (!current_source_)
        return;

    // an empty-names event only matters as the last=true finalize (drive providers to
    // finalize); a non-final empty event has nothing to do
    if (names.empty() && !last)
        return;

    if (processing_data_)
    {
        loginf << "re-entry detected (currently in '" << current_dispatch_
               << "'), deferring via queued connection";
        // @TODO: the deferred payload carries no source identity - if current_source_ were
        // swapped before it runs, it would be applied to the new source. Safe today only by
        // FIFO ordering (live) and load modality (offline).
        QMetaObject::invokeMethod(this,
            [this, names, reset, last]() {
                sourceDataChangedSlot(names, reset, last);
            }, Qt::QueuedConnection);
        return;
    }
    QScopedValueRollback<bool> guard(processing_data_, true);
    QScopedValueRollback<std::string> name_guard(current_dispatch_, "sourceDataChangedSlot");

    if (loading_done_dispatched_)
        logwrn << "called AFTER loadingDoneSlot completed - lifecycle contract violated";

    // restore the carried-over selection onto the freshly arrived buffers before the
    // views read them (selection carry-over across reloads)
    if (!names.empty())
        applyCarriedSelection(names);

    loginf << "begin, " << numViews() << " views, requires_reset " << reset;

    // live ticks only reach the views following live data
    const bool live_running = app_state_.appMode() == AppMode::LiveRunning;

    if (view_ui_)
        view_ui_->updateFromSource(*current_source_, names, reset, last, live_running);

    // distribution side-effects: data-source loaded counts (per arrival) + status-widget
    // trigger (once, on the finalize event)
    if (current_source_)
        dbContextManager().setLoadedCounts(current_source_->loadedCounts());
    if (last)
        emit dataDistributedSignal(reset);

    loginf << "end";
}

/**
 */
void ViewManager::setCurrentSource(std::shared_ptr<DBContentDataSet> source)
{
    if (current_source_ == source)
        return;

    // an outgoing operation that is still running is abandoned here: cancel it, since its
    // buffers will never be displayed. The load UX ends itself off the op's finishedSignal
    // (LoadController::opFinishedSlot) - it must, because we disconnect the op below and
    // loadingDoneSlot would never run for it.
    if (auto* op = dynamic_cast<LoadOperation*>(current_source_.get()))
    {
        if (op->isRunning())
        {
            logwrn << "abandoning a still-running load";
            op->cancel();

            // loadingDoneSlot consumes the carry-over, and this op will never reach it -
            // leaving it staged would restore this load's rec nums onto a later one
            carried_selection_.clear();
        }
    }

    if (current_source_)
        disconnect(current_source_.get(), nullptr, this, nullptr);

    current_source_ = std::move(source);

    if (current_source_)
    {
        connect(current_source_.get(), &DBContentDataSet::dataChangedSignal,
                this, &ViewManager::sourceDataChangedSlot);

        // an offline/priming LoadOperation drives the load bookends off its own state
        // machine; the live feed (not a LoadOperation) has none - its bookends come from
        // appModeSwitchSlot instead
        if (auto* op = dynamic_cast<LoadOperation*>(current_source_.get()))
        {
            connect(op, &LoadOperation::startedSignal, this, &ViewManager::loadingStartedSlot);
            connect(op, &LoadOperation::finishedSignal, this, &ViewManager::loadingDoneSlot);
        }
    }
}

/**
 */
void ViewManager::reload(bool blocking, bool measure_performance)
{
    // while live is running the feed owns the data and is the current source; a full reload
    // would swap the source away from it and lose the accumulated live data (live view
    // refreshes are handled in-widget, View::notifyViewUpdateNeeded -> liveReload). Paused
    // displays a LoadOperation like offline, so a reload there is a normal load.
    if (app_state_.appMode() == AppMode::LiveRunning)
    {
        logwrn << "reload ignored while live is running";
        return;
    }

    LoadRequest req = LoadRequest::standard();
    req.measure_db_performance_ = measure_performance;

    issueLoad(req, blocking);
}

/**
 * Paused live = an offline display over the current database: the live window prime no longer
 * bounds what is shown, and the user's filters apply as offline. From here the load button and
 * the filters (incl. the time window) work exactly as offline - reload() only refuses while
 * live is actually running. Posted from appModeSwitchSlot, so the mode may have moved on again
 * (a quick pause/resume) by the time this runs.
 */
void ViewManager::loadPausedDisplay()
{
    if (app_state_.appMode() != AppMode::LivePaused)
    {
        loginf << "no longer paused, skipping the paused display load";
        return;
    }

    issueLoad(LoadRequest::standard());
}

/**
 * Runs a request as the new display source: carries the selection over, clears the views and
 * makes the operation current_source_. The dialog/cursor are raised by loadingStartedSlot off
 * the op's startedSignal (after the engine's single-op wait), not here - so a superseded load
 * can't leak them.
 */
void ViewManager::issueLoad(const LoadRequest& req, bool blocking)
{
    // pending asynchronous view work (geo geometry builds) still reads the current
    // source's buffers and groups - wait it out before swapping the display away.
    // The modal load dialog makes this unreachable for the user; it guards RT- or
    // task-triggered reloads.
    if (hasPendingViewProcessing())
    {
        logwrn << "waiting for pending view processing before new load";
        Utils::Async::pumpUntil([this] { return !hasPendingViewProcessing(); });
    }

    // capture the outgoing selection BEFORE swapping the source away, so it can be
    // restored onto the freshly loaded buffers as they arrive (selection carry-over)
    captureSelection();

    // the layer trees keep their data rows (stale) until the new data arrives
    if (view_ui_)
        view_ui_->beginDataReload();

    clearDataInViews();

    auto op = std::make_shared<LoadOperation>(dbcont_man_, req);
    setCurrentSource(op);

    dbcont_man_.dataEngine().load(op);
    if (blocking)
        op->wait();
}

/**
 */
const std::map<std::string, std::shared_ptr<Buffer>>& ViewManager::currentBuffers() const
{
    static const std::map<std::string, std::shared_ptr<Buffer>> empty;
    return current_source_ ? current_source_->buffers() : empty;
}

/**
 */
bool ViewManager::hasMaxLatency() const
{
    return live_controller_->hasMaxLatency();
}

/**
 */
boost::posix_time::time_duration ViewManager::maxLatency() const
{
    return live_controller_->maxLatency();
}

/**
 * ASTERIX live watchdog: force one live tick (no new inserts). Delegates to the live session.
 */
void ViewManager::forceLiveUpdate()
{
    live_controller_->processLiveModeSlot();
}

/**
 * Reads the current source's selected_ flags into carried_selection_ so the selection
 * survives the upcoming source swap. A selection already staged (e.g. from a view point)
 * is kept as-is.
 */
void ViewManager::captureSelection()
{
    if (!carried_selection_.empty())
        return; // already staged (e.g. from a view point)

    if (!current_source_)
        return;

    for (const auto& buf_it : current_source_->buffers())
    {
        auto& buffer = buf_it.second;

        if (!buffer->has<bool>(dbcontent_vars::selected_var_.name())
            || !buffer->has<std::uint64_t>(dbcontent_vars::meta_var_rec_num_.name()))
            continue;

        NullableVector<bool>& selected_vec = buffer->get<bool>(dbcontent_vars::selected_var_.name());
        NullableVector<std::uint64_t>& rec_num_vec =
            buffer->get<std::uint64_t>(dbcontent_vars::meta_var_rec_num_.name());

        size_t data_size = selected_vec.contentSize();
        for (unsigned int cnt = 0; cnt < data_size; ++cnt)
        {
            if (!selected_vec.isNull(cnt) && selected_vec.get(cnt))
                carried_selection_[buf_it.first].insert(rec_num_vec.get(cnt));
        }
    }
}

/**
 * Restores the carried selection onto a single freshly arrived buffer (matched rec nums
 * are set and removed from the carry set).
 */
void ViewManager::restoreSelectionInto(const std::string& dbcontent_name, Buffer& buffer)
{
    if (!carried_selection_.count(dbcontent_name))
        return;

    auto& sel_recnums = carried_selection_.at(dbcontent_name);
    if (sel_recnums.empty())
        return;

    if (!buffer.has<bool>(dbcontent_vars::selected_var_.name())
        || !buffer.has<std::uint64_t>(dbcontent_vars::meta_var_rec_num_.name()))
        return;

    NullableVector<bool>& selected_vec = buffer.get<bool>(dbcontent_vars::selected_var_.name());
    NullableVector<std::uint64_t>& rec_num_vec =
        buffer.get<std::uint64_t>(dbcontent_vars::meta_var_rec_num_.name());

    std::map<std::uint64_t, unsigned int> unique_rec_nums =
        rec_num_vec.uniqueValuesWithIndexes(sel_recnums); // value -> index

    for (auto& rec_num_it : unique_rec_nums)
    {
        selected_vec.set(rec_num_it.second, true);
        sel_recnums.erase(rec_num_it.first);
    }
}

/**
 * Restores the carried selection onto the given contents of the current source (called
 * from sourceDataChangedSlot as buffers arrive, before the views are driven).
 */
void ViewManager::applyCarriedSelection(const std::vector<std::string>& names)
{
    if (carried_selection_.empty() || !current_source_)
        return;

    for (const auto& name : names)
    {
        auto it = current_source_->buffers().find(name);
        if (it != current_source_->buffers().end())
            restoreSelectionInto(name, *it->second);
    }
}

/**
 * Stages an explicit selection (by rec num) for the next load, replacing any current
 * selection. Used by FilterManager / view-point selection.
 */
void ViewManager::storeSelectedRecNums(const std::vector<std::uint64_t>& selected)
{
    clearSelectedRecNums(); // replace any current selection

    DBContentManager& dbcont_man = dbcont_man_;
    for (auto rec_num : selected)
        carried_selection_[dbcont_man.dbContentWithId(Utils::Number::recNumGetDBContId(rec_num))].insert(rec_num);
}

/**
 * Clears the staged carry selection and the selected_ flags on the current source.
 */
void ViewManager::clearSelectedRecNums()
{
    carried_selection_.clear();

    if (!current_source_)
        return;

    for (const auto& buf_it : current_source_->buffers())
    {
        auto& buffer = buf_it.second;
        if (buffer->has<bool>(dbcontent_vars::selected_var_.name()))
            buffer->get<bool>(dbcontent_vars::selected_var_.name()).setAll(false);
    }
}

/**
 * @TODO: the op's terminal state is ignored - Failed (empty buffers, error in result()) and
 * Cancelled (partial buffers) are finalized like a successful load, so the user sees an empty
 * or truncated result with no indication.
 */
void ViewManager::loadingDoneSlot() // emitted when all dbconts have finished loading
{
    if (processing_data_)
    {
        loginf << "re-entry detected (currently in '" << current_dispatch_
               << "'), deferring via queued connection";
        QMetaObject::invokeMethod(this, &ViewManager::loadingDoneSlot, Qt::QueuedConnection);
        return;
    }
    {
        QScopedValueRollback<bool> guard(processing_data_, true);
        QScopedValueRollback<std::string> name_guard(current_dispatch_, "loadingDoneSlot");

        // apply the pending view point onto the freshly loaded data BEFORE the views redraw
        // (preserves the former finishLoading ordering: set selection -> loadingDone redraw)
        doViewPointAfterLoad();

        loginf << "begin, " << numViews() << " views";

        load_controller_->beginViewPhase(numViews());

        using namespace boost::posix_time;
        const ptime loop_start = microsec_clock::local_time();

        // Threshold: only pump events between views once the loop has been running
        // for a while. Short loops (typical UI test loads, ~1-2 s total) finish
        // before the threshold and never pump - this keeps queued RT commands from
        // interleaving with view dispatch and breaking UI test injection. Long
        // loads (the original "WM unresponsive" case, 12+ s) cross the threshold
        // and start pumping, restoring responsiveness for the user.
        constexpr int pump_threshold_ms = 3000;

        auto viewDone = [ & ] (bool pending)
        {
            // Progress reflects views that have FINISHED processing, not ones that
            // merely started: a view processing asynchronously returns from
            // loadingDone() immediately, and advances the bar from
            // viewProcessingFinished once its work is committed.
            if (!pending)
                load_controller_->advanceViewPhase();

            auto elapsed_ms = (microsec_clock::local_time() - loop_start).total_milliseconds();
            if (elapsed_ms > pump_threshold_ms)
                pumpLoadingEvents();
        };

        if (view_ui_)
            view_ui_->loadingDone(viewDone);

        // selection carry-over consumed for this load; drop any leftover (unmatched) rec nums
        carried_selection_.clear();
    } // processing_data_ released here

    // A view may still process data asynchronously (geo geometry builds). Then the
    // load-done edge - dialog close + loadingDoneSignal - is deferred until every view
    // has reported processingFinishedSignal, so the RT wait and the UI tests see done
    // only after everything is attached, and the modal dialog keeps the user out of a
    // half-attached scene.
    if (hasPendingViewProcessing())
    {
        loading_done_deferred_ = true;
        loginf << "deferring done, views still processing";
        return;
    }

    finishLoadingDone();
}

/**
 * The deferred tail of loadingDoneSlot: dialog close + the external done bookend.
 * Runs directly when no view has pending processing, otherwise from
 * viewProcessingFinishedSlot once the last view finished.
 */
void ViewManager::finishLoadingDone()
{
    // Close the dialog OUTSIDE the re-entrancy guard (processing_data_ == false) so its
    // processEvents flushes any deferred view redraw (e.g. the geo view's) now, while the
    // dialog is still up - not after the load is marked done. Matches the pre-refactor
    // finishLoading ordering. loading_done_dispatched_ is set only after this drain, so the
    // flushed finalize is not misflagged as a late event.
    load_controller_->end();

    loading_done_dispatched_ = true;

    // bookend for external UI/view chrome consumers (owned here, not the manager)
    emit loadingDoneSignal();

    // a load allocates and frees gigabytes, which the allocators keep instead of
    // returning to the system, so the footprint grows with every load. Both halves are
    // needed: malloc_trim covers what COMPASS allocated, duckDBClean what the database
    // read allocated inside DuckDB's own jemalloc
    Utils::System::trimMemory();
    duckDBClean();

    loginf << "end";
}

/**
 * A view started its asynchronous processing.
 */
void ViewManager::viewProcessingStarted()
{
    // during a load cycle its own dialog covers the busy state; during shutdown the
    // ux is being torn down
    if (app_state_.isShutDown() || processing_data_)
        return;

    load_controller_->beginViewProcessing();
}

/**
 * A view finished its asynchronous processing. Releases the deferred done edge once no
 * view is pending anymore. No-op outside a deferred completion (loading_done_deferred_ unset).
 */
void ViewManager::viewProcessingFinished(bool was_pending)
{
    // a completion arriving during shutdown must not drive the load UX any more: the
    // views and the progress dialog are being torn down around it
    if (app_state_.isShutDown())
        return;

    // advance the view phase for the view that just finished - the dispatch loop only
    // advanced for the views that were already done when it dispatched them
    if (was_pending)
        load_controller_->advanceViewPhase();

    // interactive busy state: close it once every view committed
    if (!hasPendingViewProcessing())
        load_controller_->endViewProcessing();

    if (!loading_done_deferred_)
        return;

    if (hasPendingViewProcessing())
        return;

    loading_done_deferred_ = false;

    loginf << "all views finished processing";

    finishLoadingDone();
}

/**
 * Live-session entry bookend. The lean live counterpart of loadingStartedSlot: view chrome +
 * the external bookend, but none of the offline-op work (no load dialog/cursor - the live
 * feed is not a LoadOperation). Data has already been distributed via refreshDisplay by now.
 */
void ViewManager::beginLiveSession()
{
    if (processing_data_)
    {
        loginf << "re-entry detected (currently in '" << current_dispatch_
               << "'), deferring via queued connection";
        QMetaObject::invokeMethod(this, &ViewManager::beginLiveSession, Qt::QueuedConnection);
        return;
    }
    QScopedValueRollback<bool> guard(processing_data_, true);
    QScopedValueRollback<std::string> name_guard(current_dispatch_, "beginLiveSession");

    reload_needed_ = false;
    loading_done_dispatched_ = false;
    loading_done_deferred_ = false; // a deferred done of a superseded load is dropped

    if (view_ui_)
        view_ui_->loadingStarted();

    emit loadingStartedSignal();
}

/**
 * Live-session exit bookend. The lean live counterpart of loadingDoneSlot: view chrome + the
 * external bookend, but none of the offline-op finalize work (no view point, progress phase,
 * pumping, dialog, or selection carry-over). current_source_ is already null here (cleared in
 * appModeSwitchSlot before this runs), so no source-driven distribution can interleave.
 */
void ViewManager::endLiveSession()
{
    if (processing_data_)
    {
        loginf << "re-entry detected (currently in '" << current_dispatch_
               << "'), deferring via queued connection";
        QMetaObject::invokeMethod(this, &ViewManager::endLiveSession, Qt::QueuedConnection);
        return;
    }
    {
        QScopedValueRollback<bool> guard(processing_data_, true);
        QScopedValueRollback<std::string> name_guard(current_dispatch_, "endLiveSession");

        if (view_ui_)
            view_ui_->loadingDone({}); // no progress
    }

    loading_done_dispatched_ = true;

    emit loadingDoneSignal();
}

/**
*/
void ViewManager::appModeSwitchSlot (AppMode app_mode_previous, AppMode app_mode_current)
{
    loginf << "app_mode " << app_state_.appModeStr();

    const bool was_live = isLiveSession(app_mode_previous);
    const bool now_live = isLiveSession(app_mode_current);

    // drive the live-session state machine + swap current_source_. The feed is the source only
    // while running: a pause hands the display to its own offline load, a resume catches up on
    // the pause window and points back at the feed, an exit drops it.
    if (app_mode_current == AppMode::LiveRunning)
    {
        // the views (and the geo item provider) still refer to the outgoing source until
        // refreshDisplay below hands them the feed, and the catch-up load pumps events in
        // between => keep the outgoing source alive until the end of this block
        std::shared_ptr<DBContentDataSet> outgoing_source = current_source_;

        // leave the paused display FIRST: this cancels and disconnects a still-running paused
        // load, so it cannot drive bookends or the progress dialog while the catch-up below
        // pumps events. The feed emits nothing until refreshDisplay, so pointing at it early
        // distributes nothing.
        setCurrentSource(live_controller_->feedPtr());

        // both entries load the live window from the DB first - a fresh entry to open on the
        // recent history, a resume to catch up on what accumulated while paused - and the
        // ticks then accumulate on top
        if (app_mode_previous == AppMode::LivePaused)
            live_controller_->resumeSession();
        else
            live_controller_->startSession();

        // show that window + distribute, without a DB delete here (the every-tick bound
        // resumes on the next real tick); always replaces the views' data, so the outgoing
        // source is no longer referenced afterwards
        live_controller_->refreshDisplay();
    }
    else if (app_mode_current == AppMode::LivePaused)
    {
        // the DB keeps ingesting silently; only the display leaves live. The paused display
        // is loaded from the DB below - queued, so it runs after this app-mode switch has
        // been delivered to every receiver (filters, data sources, main window) and not
        // nested inside the signal chain. Mirrors the pre-rewrite ordering, where COMPASS
        // emitted appModeSwitchSignal first and only then ran its pause load.
        live_controller_->pauseSession();

        QMetaObject::invokeMethod(this, &ViewManager::loadPausedDisplay, Qt::QueuedConnection);
    }
    else if (was_live) // -> Offline
    {
        setCurrentSource(nullptr);
        live_controller_->stopSession(); // disarm ticks + drop the live cache
    }

    // views not following the live ticks are disabled and emptied in live
    if (view_ui_)
        view_ui_->appModeSwitch(app_mode_previous, app_mode_current);

    // live-session bookends: entering the session opens the "one long load cycle", leaving it
    // closes it. These are distinct from the offline load bookends (loadingStarted/DoneSlot,
    // driven off the LoadOperation's state machine) - a live session raises no offline dialog/
    // view-point/progress-phase work, so it gets its own lean bookend pair.
    if (!was_live && now_live)
        beginLiveSession();
    else if (was_live && !now_live)
        endLiveSession();
}

/**
 * Notifies the view manager that the reload state in a view has changed, 
 * determines the new global reload state, and informs all views about it.
 */
void ViewManager::notifyReloadStateChanged()
{
    //query views if one of them needs to reload
    const bool reload_needed = view_ui_ && view_ui_->reloadNeeded();

    logdbg << "reload needed before: " << reload_needed_ << ", now: " << reload_needed;

    //reload state has not changed? => just return
    if (reload_needed_ == reload_needed)
        return;

    //update global reload flag
    reload_needed_ = reload_needed;

    logdbg << "emitting new reload state " << reload_needed_;

    //inform views about changed reload state
    emit reloadStateChanged();
}

/**
 * Checks if a reload is needed (has been notified by a view).
 */
bool ViewManager::reloadNeeded() const
{
    return reload_needed_;
}

/**
 * Enables/disables automatic reloading in the view manager and informs all views about it.
 */
void ViewManager::enableAutomaticReload(bool enable)
{
    if (config_.automatic_reload == enable)
        return;

    config_.automatic_reload = enable;

    //inform views about changed auto-update state
    emit automaticUpdatesChanged();
}

/**
 * Enables/disables automatic redrawing in the view manager and informs all views about it.
 */
void ViewManager::enableAutomaticRedraw(bool enable)
{
    if (config_.automatic_redraw == enable)
        return;

    config_.automatic_redraw = enable;

    //inform about changed auto-update state
    emit automaticUpdatesChanged();
}

/**
 */
bool ViewManager::automaticReloadEnabled() const
{
    return config_.automatic_reload;
}

/**
 */
bool ViewManager::automaticRedrawEnabled() const
{
    return config_.automatic_redraw;
}

// void ViewManager::saveViewAsTemplate (View *view, std::string template_name)
//{
//    //view->saveConfigurationAsTemplate("Template"+view->getInstanceId());
//    saveTemplateConfiguration (view, template_name);
//}

