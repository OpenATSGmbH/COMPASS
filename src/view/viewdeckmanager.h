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

#include "iviewui.h"
#include "viewpresets.h"

#include <QObject>

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

class ViewManager;
class View;
class ViewContainer;
class ViewContainerWidget;
class ViewDeck;
class ViewPointsReportGenerator;
class ViewableDataConfig;

class QWidget;

/**
 * The UI part of the view system, created and owned by the UI host (MainWindow), installed in ViewManager as its view UI.
 * - creates and owns the view containers, the view windows and the view points report generator; ViewManager stays
 *   their configuration parent (configuration layout unchanged) and creates the stored ones when this is installed
 * - holds the view registry, the views register through their container, and the view lookups
 * - holds the view presets
 * - passes the calls of the data part to all views, brings compatible views to the front for a shown view point
 * - reports the end of the views' asynchronous processing back to the data part
 */
class ViewDeckManager : public QObject, public IViewUI
{
    Q_OBJECT

public:
    ViewDeckManager(ViewManager& view_manager, ViewDeck* main_view_deck);
    virtual ~ViewDeckManager();

    ViewManager& viewManager() { return view_manager_; }

    // view registry
    void registerView(View* view);
    void unregisterView(View* view);
    bool isRegistered(View* view) const;

    const std::map<std::string, View*>& views() const { return views_; }

    template<class T>
    std::vector<T*> viewsOfType() const
    {
        std::vector<T*> views;
        for (const auto& [ name, view ] : views_)
        {
            T* vt = dynamic_cast<T*>(view);
            if (vt != nullptr)
                views.push_back(vt);
        }

        return views;
    }

    View* latestView() const;
    ViewContainerWidget* latestViewContainer() const;
    ViewContainerWidget* containerWidget(const std::string& container_widget_name) const; // nullptr if unknown
    QWidget* latestViewWidget() const; // view widget of the latest view, for the runtime command object paths

    // containers and view windows
    ViewContainerWidget* addNewContainerWidget();
    void removeContainer(const std::string& instance_name);
    void removeContainerWidget(const std::string& instance_name);
    void deleteContainerWidget(const std::string& instance_name);

    const std::map<std::string, ViewContainer*>& containers() const { return containers_; }
    const std::map<std::string, ViewContainerWidget*>& containerWidgets() const { return container_widgets_; }

    /// Restores the views and view windows of the application start, closes the added ones.
    void resetToStartupConfiguration();

    // view classes and naming of new views
    std::map<std::string, std::string> viewClassList() const;
    unsigned int newViewNumber(const std::string& class_name) const;
    std::string newViewInstanceId(const std::string& class_name) const;
    std::string newViewName(const std::string& class_name) const;

    ViewPointsReportGenerator& viewPointsGenerator();

    bool viewPresetsEnabled() const;
    ViewPresets& viewPresets() { return presets_; }
    const ViewPresets& viewPresets() const { return presets_; }

    void updateFeatures();

    // IViewUI
    GenerateResult createChild(nlohmann::json& child_json) override final;
    void close() override final;

    void loadingStarted() override final;
    void updateFromSource(const DBContentDataSet& source,
                          const std::vector<std::string>& names,
                          bool reset,
                          bool last,
                          bool live_running) override final;
    void loadingDone(const ViewDoneFunc& view_done) override final;

    void beginDataReload() override final;
    void clearData() override final;

    void databaseOpened() override final;
    void databaseClosed() override final;
    void appModeSwitch(AppMode app_mode_previous, AppMode app_mode_current) override final;

    dbContent::VariableSet readSet(const std::string& dbcontent_name) const override final;
    bool hasPendingProcessing() const override final;
    bool reloadNeeded() const override final;
    unsigned int numViews() const override final;

private:
    void viewProcessingFinishedSlot();
    void activateCompatibleViews(const ViewableDataConfig* viewable, bool open_view_deck);

    ViewManager& view_manager_;

    ViewDeck* main_view_deck_ = nullptr; // view deck of the main window, for the main container

    std::map<std::string, ViewContainer*>       containers_;          // instance name -> container (also those of the windows)
    std::map<std::string, ViewContainerWidget*> container_widgets_;   // instance name -> view window
    unsigned int                                container_count_ = 0; // highest container / window number in use

    // copies of the stored ViewContainer and ViewContainerWidget entries created at the start, with their nested
    // view configs (a created view takes its config out of the entry), for the reset to the startup views
    std::vector<nlohmann::json> startup_container_configs_;
    bool                        adding_child_ = false; // a child added here (new window, reset) is no startup entry

    std::unique_ptr<ViewPointsReportGenerator> view_points_report_gen_;

    ViewPresets presets_;

    std::map<std::string, View*> views_; // instance name -> view

    // views whose asynchronous processing the view phase of the load still waits on (pending in loadingDone())
    std::set<View*> pending_views_;
};
