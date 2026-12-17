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

#include "compass_view_export.h"

#include <cstdint>
#include "configurable.h"
#include "iviewprovider.h"
#include "imanager.h"
#include "dbcontent/variable/variableset.h"
#include "appmode.h"

#include <QObject>

#include "boost/date_time/posix_time/ptime.hpp"
#include "boost/date_time/posix_time/posix_time_duration.hpp"

#include <functional>
#include <memory>
#include <vector>
#include <set>

class AppState;
class FilterManager;
class DBInterface;
class DBContentManager;
class JobManager;
class LicenseManager;
class ProjectionManager;
class Buffer;

namespace context
{
    class DBContextManager;
}
class DBContentDataSet;
class LiveDataFeed;
struct LoadRequest;
class ViewableDataConfig;
class ViewPointsTableModel;
class ViewPointsFilterProxyModel;
class ViewDeckManager;
class IViewUI;

class LoadController;
class LiveController;

/**
 * Data part of the view system: the displayed dataset and its load / live lifecycle, the selection, the view points,
 * the reload state and the stored read sets.
 * - reaches the views only through the installed view UI (IViewUI, ViewDeckManager), none headless
 * - configuration parent of the UI children (containers, view windows, report generator), which the view UI creates
 *   and owns
 */
class COMPASS_VIEW_API ViewManager : public QObject, public Configurable, public IViewProvider, public IManager
{
    Q_OBJECT

    friend class ViewDeckManager; // adds the UI children it decides on, keeps the read sets while resetting the views

  signals:
    void selectionChangedSignal();
    // data has been distributed to the views (offline finalize + each live tick);
    // the data-sources status widget connects here to refresh (acts only in live)
    void dataDistributedSignal(bool reset);
    // display-load lifecycle bookends (offline load + the live session as one cycle).
    // UI/view chrome consumers (MainWindow, TargetListWidget, RT waits) connect here,
    // never to DBContentManager, whose loads may be issuer-private batch loads.
    void loadingStartedSignal();
    void loadingDoneSignal();
    void unshowViewPointSignal(ViewableDataConfig* vp);
    void showViewPointSignal(ViewableDataConfig* vp);
    // right after showViewPointSignal (all its receivers consumed the view point), before the load;
    // open_view_deck = the view point asks to show its views
    void viewPointShownSignal(const ViewableDataConfig* vp, bool open_view_deck);
    void reloadStateChanged();
    void automaticUpdatesChanged();
    void databaseOpenedSignal(); // relay at the end of databaseOpenedSlot, for the view widgets
    void databaseClosedSignal(); // relay at the end of databaseClosedSlot, for the view widgets
    // live overload check of a tick attempt, forwarded from the live session (see LiveController)
    void liveOverloadCheckedSignal(unsigned int packets,
                                   double latency_s,
                                   bool overloaded,
                                   unsigned int held_ticks,
                                   unsigned int hold_ticks);
  public slots:
    void selectionChangedSlot();

    void databaseOpenedSlot();
    void databaseClosedSlot();

    void loadingStartedSlot();

    // driven by the current source's dataChangedSignal: pulls source->buffers()
    // and pushes them to the views. names empty = synthetic finalize event (skipped;
    // completion runs on loadingDoneSlot). reset = re-create all shown info.
    void sourceDataChangedSlot(const std::vector<std::string>& names, bool reset, bool last);
    void loadingDoneSlot(); // emitted when all dbconts have finished loading

    void appModeSwitchSlot(AppMode app_mode_previous, AppMode app_mode_current);

    // ASTERIX live watchdog trigger -> one live tick (delegates to the live session)
    void forceLiveUpdate();

  public:
    struct Config
    {
        bool automatic_reload = true;
        bool automatic_redraw = true;
    };

    ViewManager(nlohmann::json& config,
                Configurable& parent,
                AppState& app_state,
                DBContentManager& dbcont_man);
    virtual ~ViewManager();

    AppState& appState() { return app_state_; }
    DBContentManager& dbContentManager() { return dbcont_man_; }

    // peers, set by the composition root
    void setManagers(FilterManager& filter_manager,
                     DBInterface& db_interface,
                     context::DBContextManager& ctx_man,
                     JobManager& job_manager,
                     LicenseManager& license_manager,
                     ProjectionManager& projection_manager);
    bool checkWired() const override;
    void setLiveImportBacklogSizeFunc(const std::function<unsigned int()>& func) { live_import_backlog_size_func_ = func; }

    FilterManager& filterManager();
    DBInterface& dbInterface();
    context::DBContextManager& dbContextManager();
    JobManager& jobManager();
    LicenseManager& licenseManager();
    ProjectionManager& projectionManager();

    unsigned int liveImportBacklogSize() const; // ASTERIX packets in processing

    void init();  // data part (composition root)
    void close(); // also closes the UI children of an installed view UI

    // the views, installed once by the UI host, none headless (the view calls are then skipped);
    // installing creates the stored UI children (containers, view windows, report generator) through it
    void setViewUI(IViewUI* view_ui);
    bool hasViewUI() const { return view_ui_ != nullptr; }

    // reported by the view UI: a view started / finished its asynchronous processing,
    // was_pending = the view phase of the load waited on it
    void viewProcessingStarted();
    void viewProcessingFinished(bool was_pending);
    void viewRemoved(); // a view is gone, a deferred load-done edge may have waited on it

    void clearDataInViews() override;

    // reload the view content: builds the standard view LoadRequest, makes the
    // resulting operation the current source, and runs it through DBContentManager
    void reload(bool blocking = false, bool measure_performance = false);

    // the currently displayed data set (LoadOperation offline, LiveDataFeed live);
    // null when nothing is loaded. The single owner of the displayed buffers.
    std::shared_ptr<DBContentDataSet> currentSource() const { return current_source_; }

    // the displayed buffers (the current source's, or empty when nothing is loaded).
    // The accessor lives here, on the owner - not on DBContentManager, which holds no dataset.
    const std::map<std::string, std::shared_ptr<Buffer>>& currentBuffers() const override;

    // live-session latency, delegated to the live session (the geo view reads it via the
    // DBContentManager façade). The feed + the two controllers stay private, not exposed.
    bool hasMaxLatency() const override;
    boost::posix_time::time_duration maxLatency() const override;

    // selection carried to the next load (set by FilterManager / view-point selection)
    void storeSelectedRecNums(const std::vector<std::uint64_t>& selected) override;
    void clearSelectedRecNums();

    dbContent::VariableSet getReadSet(const std::string& dbcontent_name) override;

    // view points of the database, shown sorted and filtered through the proxy (state set by the view points widget)
    ViewPointsTableModel& viewPointsModel();
    ViewPointsFilterProxyModel& viewPointsProxyModel();
    std::vector<unsigned int> viewPoints() const;       // ids of all view points, in model order
    std::vector<unsigned int> viewedViewPoints() const; // ids of the shown view points, in proxy order

    std::pair<bool, std::string> loadViewPoints(nlohmann::json json_obj);
    void clearViewPoints();
    void addViewPoints(const std::vector <nlohmann::json>& viewpoints);

    void setCurrentViewPoint (ViewableDataConfig* viewable,
                              bool load_blocking = false,
                              bool open_view_deck = false);
    /// Same, but takes shared ownership. Use this whenever the caller cannot
    /// guarantee that the viewable outlives the load it starts - the
    /// set_view_point command is destroyed before its load completes, which
    /// would leave current_viewable_ (and the views' current_view_point_)
    /// dangling in doViewPointAfterLoad().
    void setCurrentViewPoint (std::shared_ptr<ViewableDataConfig> viewable,
                              bool load_blocking = false,
                              bool open_view_deck = false) override;
    void unsetCurrentViewPoint ();
    void doViewPointAfterLoad ();

    void selectTimeWindow(boost::posix_time::ptime ts_min, boost::posix_time::ptime ts_max);

    // disables propagation of data to the views. used when loading is performed for processing purposes

    bool isProcessingData() const override;

    // any view still processing data asynchronously (e.g. geographic view geometry
    // builds). Part of the "busy" condition: gates a second load, closing the
    // database, applying a view point and rendering a report figure.
    bool hasPendingViewProcessing() const override;

    // suppress the load/view-processing progress dialogs (wait cursor stays),
    // used for the duration of a report export - see LoadController
    void setLoadDialogsSuppressed(bool suppressed);

    LoadController& loadController() { return *load_controller_; } // progress of the view loads, shown by the UI host

    bool isInitialized() const;

    void notifyReloadStateChanged();
    bool reloadNeeded() const;
    void enableAutomaticReload(bool enable);
    void enableAutomaticRedraw(bool enable);
    bool automaticReloadEnabled() const;
    bool automaticRedrawEnabled() const;

protected:
    virtual GenerateResult generateSubConfigurable_impl(nlohmann::json& child_json) override;
    virtual void checkSubConfigurables() override;

    // for the deck manager (friend):
    // a new UI child below this configuration (e.g. a view window), created through the view UI;
    // config: its entry, empty for the defaults
    void addUIChild(const std::string& class_name,
                    const std::string& instance_name,
                    const nlohmann::json& config = nlohmann::json());

    // read sets of the views kept while the views are replaced
    void enableStoredReadSets();
    void disableStoredReadSets();

    bool hasStoredSubConfig(const std::string& class_name) const;

    // runs a request as the new display source (selection carry-over + view clear +
    // setCurrentSource); used by reload() and by the paused-display load
    void issueLoad(const LoadRequest& req, bool blocking = false);

    // loads the DB contents into the display when live is paused; posted from
    // appModeSwitchSlot so it runs after the app-mode switch has been fully delivered
    void loadPausedDisplay();

    // subscribes to the source's dataChangedSignal and takes ownership; set by
    // issueLoad() (offline/paused op) and appModeSwitchSlot (live feed)
    void setCurrentSource(std::shared_ptr<DBContentDataSet> source);

    // live-session bookends (distinct from the offline op-driven loadingStarted/DoneSlot):
    // view chrome + external loadingStarted/DoneSignal, no offline dialog/progress/viewpoint
    void beginLiveSession();
    void endLiveSession();

    // the deferred tail of loadingDoneSlot: dialog close + external done bookend
    void finishLoadingDone();

    unsigned int numViews() const; // 0 without a view UI

    // selection carry-over across (re)loads (owned here - a view concern):
    // captureSelection() reads selected_ from the current source before a reload swaps
    // it away; applyCarriedSelection() restores it onto freshly arrived buffers.
    void captureSelection();
    void applyCarriedSelection(const std::vector<std::string>& names);
    void restoreSelectionInto(const std::string& dbcontent_name, Buffer& buffer);

    AppState&         app_state_;
    DBContentManager& dbcont_man_;

    // peers, set by the composition root
    FilterManager*             filter_manager_  = nullptr;
    DBInterface*               db_interface_    = nullptr;
    context::DBContextManager* ctx_man_         = nullptr;
    JobManager*                job_manager_     = nullptr;
    LicenseManager*            license_manager_ = nullptr;
    ProjectionManager*         projection_manager_ = nullptr;

    std::function<unsigned int()> live_import_backlog_size_func_; // ASTERIX packets in processing, set by the root

    // proxy declared after the model, so it is destroyed first
    std::unique_ptr<ViewPointsTableModel>       view_points_model_;
    std::unique_ptr<ViewPointsFilterProxyModel> view_points_proxy_model_;

    Config config_;

    bool initialized_     = false;
    bool processing_data_ = false;
    bool reload_needed_   = false;

    // the load-done edge (dialog close + loadingDoneSignal) is held back because a
    // view still processes data asynchronously; released in viewProcessingFinished.
    // Cleared when a new load starts (the deferred done of a superseded load is dropped).
    bool loading_done_deferred_ = false;

    IViewUI* view_ui_ = nullptr; // the views, installed by the UI host

    // Diagnostic state for loading lifecycle:
    //   loading_done_dispatched_: set true after a loadingDoneSlot body completes,
    //     reset on loadingStartedSlot. Used to detect late sourceDataChangedSlot calls.
    //   current_dispatch_: name of slot currently inside its per-view loop, or
    //     empty when idle. Logged when re-entry happens.
    bool loading_done_dispatched_ = false;
    std::string current_dispatch_;

    std::shared_ptr<DBContentDataSet> current_source_; // subscribed data source

    std::unique_ptr<LoadController> load_controller_; // view-load dialog/cursor/progress
    std::unique_ptr<LiveController> live_controller_; // live session: feed + tick

    std::map<std::string, std::set<std::uint64_t>> carried_selection_; // selected rec nums carried between loads

    ViewableDataConfig* current_viewable_ {nullptr};
    /// Set when the viewable was handed over with shared ownership, to keep it
    /// alive for as long as current_viewable_ points at it. Empty for the
    /// ViewPoints owned by ViewPointsTableModel, which are passed raw.
    std::shared_ptr<ViewableDataConfig> current_viewable_owned_;
    bool view_point_data_selected_ {false};

    bool use_tmp_stored_readset_ {false};
    std::map<std::string, dbContent::VariableSet> tmp_stored_readset_;
};
