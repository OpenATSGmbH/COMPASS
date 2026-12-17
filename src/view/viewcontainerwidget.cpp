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

#include "viewcontainerwidget.h"
#include "licensemanager.h"
#include "appstate.h"

#include "config.h"
#include "files.h"
#include "logger.h"
#include "stringconv.h"
#include "viewcontainer.h"
#include "viewdeck.h"
#include "viewmanager.h"
#include "viewdeckmanager.h"
#include "ui_test_common.h"

#include <QMoveEvent>
#include <QResizeEvent>
#include <QPushButton>
#include <QVBoxLayout>
#include <QMessageBox>

using namespace Utils;

// ViewContainerWidget::ViewContainerWidget(const std::string& class_name,
//                                          const std::string& instance_name,
//                                          ViewManager* view_manager)
//     : QWidget(nullptr),
//       Configurable(class_name, instance_name, view_manager),
//       view_manager_(*view_manager)

ViewContainerWidget::ViewContainerWidget(nlohmann::json& config,
                                         ViewManager& view_manager,
                                         ViewDeckManager& deck_manager)
    : QWidget(nullptr),
      Configurable(config, &view_manager),
      view_manager_(view_manager),
      deck_manager_(deck_manager)
{
    logdbg << "instance " << instanceName();

    registerParameter("pos_x", &pos_x_, 0u);
    registerParameter("pos_y", &pos_y_, 0u);
    registerParameter("width", &width_, 1200u);
    registerParameter("height", &height_, 900u);
    registerParameter("min_width", &min_width_, 1200u);
    registerParameter("min_height", &min_height_, 900u);

    name_ = "Window" + std::to_string(String::getAppendedInt(instanceName()));

    //set a nice object name by which we can differentiate multiple windows in qt's object hierarchy
    UI_TEST_OBJ_NAME(this, QString::fromStdString(name_))

    QIcon ats_icon(Files::getIconFilepath("ats.png").c_str());
    setWindowIcon(ats_icon);  // for the glory of the empire

    QHBoxLayout* layout = new QHBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    // no host for the collapse requests of the deck: a window without Flight Deck always shows a view
    view_deck_ = new ViewDeck();
    layout->addWidget(view_deck_->viewArea(), 1);
    layout->addWidget(view_deck_);

    // setLayout (layout);
    setMinimumSize(QSize(min_width_, min_height_));
    setGeometry(pos_x_, pos_y_, width_, height_);

    setAttribute(Qt::WA_DeleteOnClose, true);

    createSubConfigurables();

    if (view_manager_.appState().settings().disable_add_remove_views)
        setWindowFlags(Qt::Window | Qt::WindowMinimizeButtonHint | Qt::WindowMaximizeButtonHint);

    show();

    logdbg << "end";
}

ViewContainerWidget::~ViewContainerWidget()
{
    loginf;

    traced_assert(view_container_);
    delete view_container_;
    view_container_ = nullptr;

    loginf << "done";
}

GenerateResult ViewContainerWidget::generateSubConfigurable_impl(nlohmann::json& child_json)
{
    const auto& class_name = Configuration::getClassName(child_json);

    if (class_name.compare("ViewContainer") == 0)
    {
        traced_assert(view_deck_);
        traced_assert(!view_container_);
        view_container_ = new ViewContainer(child_json, view_manager_, deck_manager_, this,
                                            view_deck_, String::getAppendedInt(instanceName()));
        traced_assert(view_container_);
    }
    else
        return GenerateResult::Unknown;

    return GenerateResult::Generated;
}

void ViewContainerWidget::checkSubConfigurables()
{
    if (!view_container_)
    {
        createSubConfigurableFromConfig("ViewContainer", instanceName() + "ViewContainer0");
        traced_assert(view_container_);
    }
}

ViewContainer& ViewContainerWidget::viewContainer() const { return *view_container_; }

void ViewContainerWidget::closeEvent(QCloseEvent* event)
{
    loginf << "instance " << instanceName();

    deck_manager_.removeContainerWidget(instanceName());
    QWidget::closeEvent(event);
}

void ViewContainerWidget::moveEvent(QMoveEvent* event)
{
    logdbg << instanceName();
    pos_x_ = event->pos().x();
    pos_y_ = event->pos().y();
}

void ViewContainerWidget::resizeEvent(QResizeEvent* event)
{
    logdbg << instanceName();
    width_ = event->size().width();
    height_ = event->size().height();
}

void ViewContainerWidget::updateWindowTitle()
{
    std::string title = view_manager_.licenseManager().versionString(view_manager_.appState().appVersion()) + " " + name_;
    QWidget::setWindowTitle(title.c_str());
}

void ViewContainerWidget::updateFeatures()
{
    updateWindowTitle();
}
