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

#include "viewdeckmanager.h"
#include "viewmanager.h"
#include "viewcontainer.h"
#include "viewcontainerwidget.h"
#include "view.h"
#include "viewwidget.h"
#include "viewpointsreportgenerator.h"
#include "viewpointgenerator.h"
#include "viewabledataconfig.h"

#include "stringconv.h"
#include "logger.h"
#include "traced_assert.h"

#include "boost/date_time/posix_time/posix_time.hpp"

#include <QScopedValueRollback>
#include <QTimer>

#define SCAN_PRESETS

using namespace Utils;

namespace
{
    /**
    */
    double secondsSince(const boost::posix_time::ptime& start)
    {
        return (boost::posix_time::microsec_clock::local_time() - start).total_milliseconds() / 1000.0;
    }
}

/**
*/
ViewDeckManager::ViewDeckManager(ViewManager& view_manager, ViewDeck* main_view_deck)
:   view_manager_  (view_manager)
,   main_view_deck_(main_view_deck)
{
    traced_assert(main_view_deck_);

#ifdef SCAN_PRESETS
    // before the views are created (on install)
    if (!presets_.scanForPresets())
        logwrn << "view presets could not be loaded";
#endif

    // after every view consumed the view point
    connect(&view_manager_, &ViewManager::viewPointShownSignal, this, &ViewDeckManager::activateCompatibleViews);
}

/**
*/
ViewDeckManager::~ViewDeckManager() = default;

/**
 * Creates a UI child stored below ViewManager, which stays its configuration parent.
 * Notice: the containers not added here (new window, reset) are the startup ones, their entries are copied before the
 * views take their configs out of them.
*/
GenerateResult ViewDeckManager::createChild(nlohmann::json& child_json)
{
    const auto& class_name    = Configuration::getClassName(child_json);
    const auto& instance_name = Configuration::getInstanceName(child_json);

    logdbg << "class_name " << class_name << " instance_name " << instance_name;

    if (!adding_child_ && (class_name == "ViewContainer" || class_name == "ViewContainerWidget"))
    {
        startup_container_configs_.push_back(child_json);
        Configuration::convertSubConfigsFormat(startup_container_configs_.back());
    }

    if (class_name == "ViewContainer")
    {
        ViewContainer* container = new ViewContainer(child_json, view_manager_, *this, &view_manager_, main_view_deck_, 0);

        traced_assert(containers_.count(instance_name) == 0);
        containers_[ instance_name ] = container;

        container_count_ = std::max(container_count_, (unsigned int)String::getAppendedInt(instance_name));
    }
    else if (class_name == "ViewContainerWidget")
    {
        ViewContainerWidget* container_widget = new ViewContainerWidget(child_json, view_manager_, *this);

        const std::string& container_name = container_widget->viewContainer().instanceName();

        traced_assert(containers_.count(container_name) == 0);
        containers_[ container_name ] = &container_widget->viewContainer();

        traced_assert(container_widgets_.count(instance_name) == 0);
        container_widgets_[ instance_name ] = container_widget;

        container_count_ = std::max(container_count_, (unsigned int)String::getAppendedInt(instance_name));
    }
    else if (class_name == "ViewPointsReportGenerator")
    {
        traced_assert(!view_points_report_gen_);
        view_points_report_gen_.reset(new ViewPointsReportGenerator(child_json, &view_manager_, *this));
    }
    else
    {
        return GenerateResult::Unknown;
    }

    return GenerateResult::Generated;
}

/**
 * Deletes the view windows, the containers with their views and the report generator.
*/
void ViewDeckManager::close()
{
    logdbg;

    while (!container_widgets_.empty())
    {
        auto first_it = container_widgets_.begin();
        logdbg << "deleting container widget " << first_it->first;
        delete first_it->second; // deletes the respective view container, which removes itself from this
        container_widgets_.erase(first_it);
    }

    while (!containers_.empty())
    {
        auto first_it = containers_.begin();
        logdbg << "deleting container " << first_it->first;
        delete first_it->second; // removes itself from this
    }

    view_points_report_gen_ = nullptr;
}

/**
*/
ViewContainerWidget* ViewDeckManager::addNewContainerWidget()
{
    logdbg;

    ++container_count_;
    const std::string container_widget_name = "ViewWindow" + std::to_string(container_count_);

    {
        QScopedValueRollback<bool> adding_guard(adding_child_, true);
        view_manager_.addUIChild("ViewContainerWidget", container_widget_name);
    }

    traced_assert(container_widgets_.count(container_widget_name) == 1);

    return container_widgets_.at(container_widget_name);
}

/**
*/
void ViewDeckManager::removeContainer(const std::string& instance_name)
{
    logdbg << "instance " << instance_name;

    if (!containers_.erase(instance_name))
        throw std::runtime_error("ViewDeckManager: removeContainer: key not found");
}

/**
*/
void ViewDeckManager::removeContainerWidget(const std::string& instance_name)
{
    logdbg << "instance " << instance_name;

    if (!container_widgets_.erase(instance_name))
        throw std::runtime_error("ViewDeckManager: removeContainerWidget: key not found");
}

/**
*/
void ViewDeckManager::deleteContainerWidget(const std::string& instance_name)
{
    logdbg << "instance " << instance_name;

    auto it = container_widgets_.find(instance_name);

    if (it == container_widgets_.end())
        throw std::runtime_error("ViewDeckManager: deleteContainerWidget: key not found");

    it->second->deleteLater();
    container_widgets_.erase(it);
}

/**
 * Notice: uses the container entries copied when they were created at the start (see createChild()).
*/
void ViewDeckManager::resetToStartupConfiguration()
{
    loginf;

    const auto& startup_configs = startup_container_configs_;

    view_manager_.enableStoredReadSets();

    // deleted directly: deleteLater() would delete a recreated window of the same name
    while (!container_widgets_.empty())
    {
        auto first_it = container_widgets_.begin();
        logdbg << "deleting container widget " << first_it->first;
        delete first_it->second; // removes its view container and its config entry
        container_widgets_.erase(first_it);
    }

    auto startupConfig = [ & ] (const std::string& class_name, const std::string& instance_name) -> const nlohmann::json*
    {
        for (const auto& config : startup_configs)
            if (Configuration::getClassName(config) == class_name
                && Configuration::getInstanceName(config) == instance_name)
                return &config;
        return nullptr;
    };

    // only the main containers are left, a container created after the start gets no views
    for (auto& [ name, container ] : containers_)
    {
        logdbg << "resetting container " << name;
        const nlohmann::json* config = startupConfig(container->className(), name);
        container->resetToConfig(config ? *config : nlohmann::json::object());
    }

    QScopedValueRollback<bool> adding_guard(adding_child_, true);

    for (const auto& config : startup_configs)
    {
        if (Configuration::getClassName(config) != "ViewContainerWidget")
            continue;

        logdbg << "creating container widget " << Configuration::getInstanceName(config);
        view_manager_.addUIChild("ViewContainerWidget", Configuration::getInstanceName(config), config);
    }

    view_manager_.disableStoredReadSets();
}

/**
 * Returns the creatable view classes (class name -> display name), from the view factory.
*/
std::map<std::string, std::string> ViewDeckManager::viewClassList() const
{
    const auto& factory = ViewContainer::viewFactory();

    std::map<std::string, std::string> classes;

    for (const auto& class_name : factory.classNames())
        classes[ class_name ] = factory.displayName(class_name);

    return classes;
}

/**
*/
unsigned int ViewDeckManager::newViewNumber(const std::string& class_name) const
{
    int max_number = -1;

    for (const auto& [ name, view ] : views_)
    {
        if (view->className() != class_name)
            continue;

        max_number = std::max(max_number, (int)String::getAppendedInt(view->instanceName()));
    }

    return max_number + 1;
}

/**
*/
std::string ViewDeckManager::newViewInstanceId(const std::string& class_name) const
{
    return class_name + std::to_string(newViewNumber(class_name));
}

/**
*/
std::string ViewDeckManager::newViewName(const std::string& class_name) const
{
    traced_assert(ViewContainer::viewFactory().canCreate(class_name));
    return ViewContainer::viewFactory().displayName(class_name) + " " + std::to_string(newViewNumber(class_name));
}

/**
*/
ViewPointsReportGenerator& ViewDeckManager::viewPointsGenerator()
{
    traced_assert(view_points_report_gen_);
    return *view_points_report_gen_;
}

/**
*/
bool ViewDeckManager::viewPresetsEnabled() const
{
#ifdef SCAN_PRESETS
    return true;
#else
    return false;
#endif
}

/**
*/
View* ViewDeckManager::latestView() const
{
    std::uint64_t latest      = 0;
    View*         latest_view = nullptr;

    for (const auto& [ name, view ] : views_)
    {
        if (view->created() > latest)
        {
            latest      = view->created();
            latest_view = view;
        }
    }

    return latest_view;
}

/**
*/
ViewContainerWidget* ViewDeckManager::latestViewContainer() const
{
    std::uint64_t        latest           = 0;
    ViewContainerWidget* latest_container = nullptr;

    for (const auto& [ name, container_widget ] : container_widgets_)
    {
        if (container_widget->viewContainer().created() > latest)
        {
            latest           = container_widget->viewContainer().created();
            latest_container = container_widget;
        }
    }

    return latest_container;
}

/**
*/
ViewContainerWidget* ViewDeckManager::containerWidget(const std::string& container_widget_name) const
{
    auto it = container_widgets_.find(container_widget_name);
    if (it == container_widgets_.end())
        return nullptr;

    return it->second;
}

/**
*/
QWidget* ViewDeckManager::latestViewWidget() const
{
    View* view = latestView();
    if (!view)
        return nullptr;

    return view->getCentralWidget()->findChild<ViewWidget*>();
}

/**
 * For each view container, if the view selected in its View Deck does not accept any annotation feature type present
 * in the viewable, switches the container to the first view (in container order) that does. No switch occurs when the
 * current view is already compatible, when no container holds a compatible view, when the viewable has no annotation
 * features, or when the View Deck is collapsed and open_view_deck is false. With open_view_deck, a collapsed View Deck
 * opens and shows a compatible view.
 * Notice: runs after every view consumed the view point (and so registered any annotation). Switching before would
 * make a not-yet-shown widget try to render mid-setup (the GridView duplicates its legend / skips the chart on that path).
*/
void ViewDeckManager::activateCompatibleViews(const ViewableDataConfig* viewable, bool open_view_deck)
{
    if (!viewable)
        return;

    auto features = ViewPointGenVP::scanForFeatures(viewable->data());
    if (features.empty())
        return;

    std::set<std::string> feature_types;
    for (const auto& f : features)
    {
        if (f.feature_json.is_object()
            && f.feature_json.contains(ViewPointGenFeature::FeatureTypeFieldType))
        {
            feature_types.insert(
                f.feature_json[ViewPointGenFeature::FeatureTypeFieldType].get<std::string>());
        }
    }
    if (feature_types.empty())
        return;

    auto supports = [&feature_types](View* v) {
        if (!v)
            return false;
        auto accepted = v->acceptedAnnotationFeatureTypes();
        for (const auto& t : feature_types)
            if (accepted.count(t))
                return true;
        return false;
    };

    for (const auto& entry : containers_)
    {
        ViewContainer* container = entry.second;
        if (!container)
            continue;

        const bool collapsed = container->viewDeckCollapsed();

        // the user hid the views, only an explicit request brings them back
        if (collapsed && !open_view_deck)
            continue;

        View* current = container->currentView();
        if (current && supports(current))
        {
            if (collapsed)
                current->showInViewDeck();
            continue;
        }

        for (const auto& v : container->getViews())
        {
            if (supports(v.get()))
            {
                View* view_to_show = v.get();
                view_to_show->showInViewDeck();

                // QtCharts occasionally leaves the chart unrendered on a
                // tab's first show this session - the user then sees the
                // legend stretched across the chart area and only a manual
                // resize triggers a redraw. Forcing a geometry refresh after
                // the show event has run does the same thing programmatically.
                QWidget* central = view_to_show->getCentralWidget();
                if (central)
                {
                    QTimer::singleShot(0, central, [central]()
                    {
                        central->updateGeometry();
                        central->update();
                    });
                }
                break;
            }
        }
    }
}

/**
*/
void ViewDeckManager::updateFeatures()
{
    for (const auto& [ name, container_widget ] : container_widgets_)
        if (container_widget)
            container_widget->updateFeatures();

    for (const auto& [ name, view ] : views_)
        if (view)
            view->updateFeatures();
}

/**
*/
void ViewDeckManager::registerView(View* view)
{
    logdbg;

    traced_assert(view);
    traced_assert(!isRegistered(view));

    views_[ view->instanceName() ] = view;

    // deferred load-done edge: a view with asynchronous processing (geo geometry
    // builds) reports completion here; the connection dies with the view
    connect(view, &View::processingFinishedSignal, this, &ViewDeckManager::viewProcessingFinishedSlot);

    // interactive busy state: processing starting outside a load cycle shows the
    // modal busy dialog, so user interaction cannot mutate view state under a worker
    connect(view, &View::processingStartedSignal, &view_manager_, &ViewManager::viewProcessingStarted);
}

/**
*/
void ViewDeckManager::unregisterView(View* view)
{
    traced_assert(view);
    traced_assert(isRegistered(view));

    logdbg << view->getName();

    views_.erase(view->instanceName());

    // a removed view can no longer report processingFinishedSignal => no longer waited on
    pending_views_.erase(view);

    view_manager_.viewRemoved();
}

/**
*/
bool ViewDeckManager::isRegistered(View* view) const
{
    traced_assert(view);
    return views_.count(view->instanceName()) > 0;
}

/**
*/
void ViewDeckManager::loadingStarted()
{
    pending_views_.clear();

    for (auto& [ name, view ] : views_)
        view->loadingStarted();
}

/**
*/
void ViewDeckManager::updateFromSource(const DBContentDataSet& source,
                                       const std::vector<std::string>& names,
                                       bool reset,
                                       bool last,
                                       bool live_running)
{
    for (auto& [ name, view ] : views_)
    {
        // live ticks only reach views following live data, the others were cleared on live entry
        if (live_running && !view->followsLiveData())
            continue;

        const auto start = boost::posix_time::microsec_clock::local_time();

        // the single data-delivery callback: the view pulls buffers/index from the source
        // in its updateFromSource_impl (finalizing on last=true); an item provider (geo,
        // owned by the derived widget) is fed here too. names empty on the last=true finalize.
        view->updateFromSource(source, names, reset, last);

        loginf << "view " << name << " took " << String::timeStringFromDouble(secondsSince(start), true);
    }
}

/**
*/
void ViewDeckManager::loadingDone(const ViewDoneFunc& view_done)
{
    for (auto& [ name, view ] : views_)
    {
        const auto start = boost::posix_time::microsec_clock::local_time();

        view->loadingDone();

        loginf << "view " << name << " took " << String::timeStringFromDouble(secondsSince(start), true);

        if (!view_done)
            continue;

        // a view processing asynchronously returns from loadingDone() immediately and is
        // reported finished from viewProcessingFinishedSlot once its work is committed
        const bool pending = view->hasPendingProcessing();
        if (pending)
            pending_views_.insert(view);

        view_done(pending);
    }
}

/**
*/
void ViewDeckManager::beginDataReload()
{
    for (auto& [ name, view ] : views_)
        view->beginDataReload();
}

/**
*/
void ViewDeckManager::clearData()
{
    for (auto& [ name, view ] : views_)
        view->clearData();
}

/**
*/
void ViewDeckManager::databaseOpened()
{
    for (auto& [ name, view ] : views_)
        view->databaseOpened();
}

/**
*/
void ViewDeckManager::databaseClosed()
{
    for (auto& [ name, view ] : views_)
        view->databaseClosed();
}

/**
*/
void ViewDeckManager::appModeSwitch(AppMode app_mode_previous, AppMode app_mode_current)
{
    for (auto& [ name, view ] : views_)
    {
        view->appModeSwitch(app_mode_previous, app_mode_current);

        if (app_mode_current == AppMode::LiveRunning)
        {
            const bool follows_live = view->followsLiveData();

            view->enableInViewDeck(follows_live);

            // views not following the live ticks would keep showing data of the previous source (e.g. the
            // table view with row indices into buffers the ticks change) => empty until the next offline
            // or paused display load
            if (!follows_live)
                view->clearData();
        }
        else
        {
            view->enableInViewDeck(true);
        }
    }
}

/**
*/
dbContent::VariableSet ViewDeckManager::readSet(const std::string& dbcontent_name) const
{
    dbContent::VariableSet read_set;

    for (const auto& [ name, view ] : views_)
        read_set.add(view->getSet(dbcontent_name));

    return read_set;
}

/**
*/
bool ViewDeckManager::hasPendingProcessing() const
{
    for (const auto& [ name, view ] : views_)
        if (view->hasPendingProcessing())
            return true;

    return false;
}

/**
*/
bool ViewDeckManager::reloadNeeded() const
{
    for (const auto& [ name, view ] : views_)
    {
        if (!view->reloadNeeded())
            continue;

        logdbg << "view '" << name << "' needs to reload";
        return true;
    }

    return false;
}

/**
*/
unsigned int ViewDeckManager::numViews() const
{
    return (unsigned int)views_.size();
}

/**
 * A view finished its asynchronous processing. Notice: it counts for the view phase of the load only if the
 * phase waited on it and it has not started processing again.
*/
void ViewDeckManager::viewProcessingFinishedSlot()
{
    View* view = qobject_cast<View*>(sender());

    const bool was_pending = view && !view->hasPendingProcessing() && pending_views_.erase(view) > 0;

    view_manager_.viewProcessingFinished(was_pending);
}
