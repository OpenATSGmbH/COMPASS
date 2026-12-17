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

#include "viewcontainer.h"
#include "appstate.h"

//#include "config.h"
#include "tableview.h"
#include "histogramview.h"
#include "scatterplotview.h"
#include "gridview.h"
#include "logger.h"
//#include "mainloadwidget.h"
//#include "stringconv.h"
#include "view.h"
#include "viewcontainer.h"
#include "viewdeck.h"
#include "viewmanager.h"
#include "viewdeckmanager.h"
#include "rtcommand_helpers.h"
#include "viewwidget.h"

#include "json.hpp"

#include <QInputDialog>
#include <QMenu>

//unsigned int ViewContainer::view_count_ = 0;

using namespace Utils;
using namespace std;

// ViewContainer::ViewContainer(const std::string& class_name,
//                              const std::string& instance_name,
//                              Configurable* parent,
//                              ViewManager* view_manager,
//                              QTabWidget* tab_widget,
//                              int window_cnt)
//     : QObject(),
//       Configurable(class_name, instance_name, parent),
//       view_manager_(*view_manager),

ViewContainer::ViewContainer(nlohmann::json& config,
                             ViewManager& view_manager,
                             ViewDeckManager& deck_manager,
                             Configurable* parent,
                             ViewDeck* view_deck,
                             int window_cnt)
    : QObject(),
      Configurable(config, parent),
      view_manager_(view_manager),
      deck_manager_(deck_manager),
      view_deck_(view_deck),
      window_cnt_(window_cnt)
{
    logdbg << "window " << window_cnt_;
    traced_assert(view_deck_);

    static std::uint64_t creation_counter = 0;
    creation_index_ = ++creation_counter;

    disable_add_remove_views_ = view_manager_.appState().settings().disable_add_remove_views;

    view_deck_->setAddRemoveEnabled(!disable_add_remove_views_);

    connect(view_deck_, &ViewDeck::addViewRequestedSignal, this, &ViewContainer::showAddViewMenuSlot);
    connect(view_deck_, &ViewDeck::closeViewRequestedSignal, this, &ViewContainer::closeViewSlot);

    createSubConfigurables();
}

ViewContainer::~ViewContainer()
{
    logdbg;

    deck_manager_.removeContainer(instanceName());

    logdbg << "views list";
    for (auto& view : views_)
        logdbg << "view " << view->instanceName();

    views_.clear();

    logdbg << "done";
}

void ViewContainer::addView(const std::string& class_name)
{
    traced_assert(!disable_add_remove_views_);

    std::string instance_name = deck_manager_.newViewInstanceId(class_name);
    std::string view_name = deck_manager_.newViewName(class_name);
    auto& child_json = addNewSubConfiguration(class_name, instance_name);
    child_json[Configuration::ParameterSection]["name"] = view_name;
    createSubConfigurable(child_json);

    // a view added by the user is shown, the views from the configuration keep the first one selected
    views_.back()->showInViewDeck();
}

void ViewContainer::enableView(QWidget* widget, bool value)
{
    traced_assert(widget);
    view_deck_->setViewEnabled(widget, value);
}

void ViewContainer::showView(QWidget* widget)
{
    traced_assert(widget);
    view_deck_->showView(widget);
}

View* ViewContainer::currentView() const
{
    QWidget* current = view_deck_->currentView();
    if (!current)
        return nullptr;
    for (const auto& v : views_)
        if (v && v->getCentralWidget() == current)
            return v.get();
    return nullptr;
}

bool ViewContainer::viewDeckCollapsed() const
{
    return view_deck_->collapsed();
}

// void ViewContainer::addTemplateView (std::string template_name)
//{
//    std::string view_name = template_name+intToString(ViewContainerWidget::getViewCount());
//    std::map<std::string, Configuration> &templates =
//    ViewManager::getInstance().getConfiguration()
//            .getConfigurationTemplates ();
//    traced_assert(templates.find (template_name) != templates.end());
//    Configuration view_config = templates [template_name];
//    view_config.setInstanceId(view_name);
//    view_config.setTemplate(false, "");

//    configuration_.addNewSubConfiguration(view_config);

//    createSubConfigurableFromConfig(view_config.getClassId(), view_config.getInstanceId());
//}

void ViewContainer::addView(View* view)
{
    traced_assert(view);
    QWidget* w = view->getCentralWidget();
    traced_assert(w);

    QString tool_tip_info;

    //in localbuild we show some info about how the view is reachable via rtcommands
#if USE_EXPERIMENTAL_SOURCE == true
    if (!AppState::isAppImage())
        tool_tip_info = rtcommand::getTooltip(view->getViewWidget(), view);
#endif

    view_deck_->addView(w,
                        view->instanceName(),
                        QString::fromStdString(view->getName()),
                        QString::fromStdString(view->deckName()),
                        view->deckIcon(),
                        tool_tip_info);
}

void ViewContainer::closeViewSlot(QWidget* view_widget)
{
    traced_assert(!disable_add_remove_views_);

    auto iter = std::find_if(views_.begin(), views_.end(),
                             [view_widget](const unique_ptr<View>& x) { return x->getCentralWidget() == view_widget;});

    traced_assert(iter != views_.end());

    views_.erase(iter);
}

void ViewContainer::addNewViewSlot()
{
    traced_assert(!disable_add_remove_views_);

    QAction* action = dynamic_cast<QAction*>(sender());
    traced_assert(action);

    QVariant location_var = action->property("location");
    traced_assert(location_var.isValid());

    string location = location_var.toString().toStdString();

    QVariant class_name_var = action->property("class_name");
    traced_assert(class_name_var.isValid());

    string class_name = class_name_var.toString().toStdString();

    loginf << "location " << location << " class_name " << class_name;

    if (location == "here")
        addView(class_name);
    else if (location == "new")
    {
        ViewContainerWidget* container_widget = deck_manager_.addNewContainerWidget();
        container_widget->viewContainer().addView(class_name);
    }
    else
        logerr << "unknown location '" << location << "'";
}

const std::vector<std::unique_ptr<View>>& ViewContainer::getViews() const { return views_; }

/**
 * Built-in views, plus the plugin views without creator (set by their plugin, e.g. geo_view::initViews()).
 */
ViewContainer::viewFactoryType& ViewContainer::viewFactory()
{
    static viewFactoryType factory = { { "TableView",       &viewFactoryType::createDefault<TableView>,       "Table View",       "Table"   },
                                       { "HistogramView",   &viewFactoryType::createDefault<HistogramView>,   "Histogram View",   "Histo"   },
                                       { "ScatterPlotView", &viewFactoryType::createDefault<ScatterPlotView>, "Scatterplot View", "Scatter" },
                                       { "GridView",        &viewFactoryType::createDefault<GridView>,        "Grid View",        "Grid"    },
                                       { "GeographicView",  nullptr,                                          "Geographic View",  "Geo",
                                         CreationSource::Plugin } };
    return factory;
}

/**
 * Takes over a view created by the view factory.
 */
void ViewContainer::childCreated(Configurable* child)
{
    auto view = dynamic_cast<View*>(child);
    traced_assert(view);

    views_.emplace_back(view);

    view->init();
    addView(view);
}

void ViewContainer::checkSubConfigurables()
{
    // move along sir
}

std::string ViewContainer::getWindowName()
{
    if (window_cnt_ == 0)
        return "MainWindow";
    else
        return "Window" + std::to_string(window_cnt_);
}

void ViewContainer::showAddViewMenuSlot()
{
    loginf << "window " << window_cnt_;
    traced_assert(!disable_add_remove_views_);

    QMenu menu;

    QMenu* here_menu = menu.addMenu("Add Here");
    for (auto& class_it : deck_manager_.viewClassList()) // class name, name
    {
        QAction* action = here_menu->addAction(class_it.second.c_str());
        action->setProperty("location", "here");
        action->setProperty("class_name", class_it.first.c_str());
        connect (action, &QAction::triggered, this, &ViewContainer::addNewViewSlot);
    }

    QMenu* new_menu = menu.addMenu("Add In New Window");
    for (auto& class_it : deck_manager_.viewClassList())
    {
        QAction* action = new_menu->addAction(class_it.second.c_str());
        action->setProperty("location", "new");
        action->setProperty("class_name", class_it.first.c_str());
        connect (action, &QAction::triggered, this, &ViewContainer::addNewViewSlot);
    }

    menu.setObjectName("add_view_menu");
    menu.exec(QCursor::pos());
}

void ViewContainer::resetToConfig(const nlohmann::json& container_config)
{
    while (!views_.empty())
        views_.pop_back(); // removes the view config entry

    if (container_config.contains(Configuration::SubConfigSection))
    {
        for (const auto& view_config : container_config.at(Configuration::SubConfigSection))
        {
            const auto& class_name    = Configuration::getClassName(view_config);
            const auto& instance_name = Configuration::getInstanceName(view_config);

            // the entry of a skipped view (plugin not present) is kept unchanged
            if (getConfiguration().hasSubConfiguration(class_name, instance_name))
                continue;

            addNewSubConfiguration(class_name, instance_name) = view_config;
        }
    }

    createSubConfigurables();
}

// void ViewContainerWidget::saveViewTemplate ()
//{
//    traced_assert(last_active_manage_button_);

//    traced_assert(view_manage_buttons_.find (last_active_manage_button_) != view_manage_buttons_.end());
//    View *view = view_manage_buttons_ [last_active_manage_button_];

//    bool ok;
//    QString text = QInputDialog::getText(this, tr("Save View Template"),
//                                         tr("Template Name"), QLineEdit::Normal,
//                                         view->getInstanceId().c_str(), &ok);
//    if (ok && !text.isEmpty())
//    {
//        loginf << "for view " << view->getInstanceId() <<
//                " as template " << text.toStdString();
//        //TODO
//        //ViewManager::getInstance().saveViewAsTemplate (view, text.toStdString());
//    }

//    last_active_manage_button_=0;
//}

