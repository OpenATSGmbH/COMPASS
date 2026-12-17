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

#include "widgetobjectresolver.h"
#include "viewdeckmanager.h"
#include "viewcontainerwidget.h"
#include "ui_test_find.h"
#include "rtcommand.h"

#include "stringconv.h"

#include <QApplication>
#include <QMainWindow>
#include <QDialog>
#include <QMenu>

using namespace rtcommand;

/**
 */
WidgetObjectResolver::WidgetObjectResolver(ViewDeckManager& deck_manager)
:   deck_manager_(deck_manager)
{
}

/**
 * Finds the object below the given widget root, the path is the rest of the object path.
 */
std::pair<FindObjectErrCode, QObject*> WidgetObjectResolver::findUIObject(const std::string& root,
                                                                          const std::vector<std::string>& path)
{
    std::string remainder = Utils::String::compress(path, RTCommand::ObjectPathSeparator);

    if (root == "mainwindow")
    {
        return ui_test::findObject(ui_test::mainWindow(), remainder.c_str());
    }
    else if (root.find("window") == 0)
    {
        //HACK, ViewContainerWidget could be a non-modal QDialog instead of a free-floating QWidget
        QString num = QString::fromStdString(root).remove("window");

        bool ok;
        num.toInt(&ok);

        if (ok)
        {
            QString view_container_name = "ViewWindow" + num;

            QWidget* container = deck_manager_.containerWidget(view_container_name.toStdString());
            if (!container)
                return std::make_pair(FindObjectErrCode::NotFound, nullptr);

            return ui_test::findObject(container, remainder.c_str());
        }
    }
    else if (root == "last_window")
    {
        QWidget* last_window = deck_manager_.latestViewContainer();
        if (!last_window)
            return std::make_pair(FindObjectErrCode::NotFound, nullptr);

        return ui_test::findObject(last_window, remainder.c_str());
    }
    else if (root == "last_view")
    {
        auto last_view_widget = deck_manager_.latestViewWidget();
        if (!last_view_widget)
            return std::make_pair(FindObjectErrCode::NotFound, nullptr);

        return ui_test::findObject(last_view_widget, remainder.c_str());
    }
    else if (root == "dialog")
    {
        return ui_test::findObject(ui_test::activeDialog(), remainder.c_str());
    }
    else if (root == "popup")
    {
        return ui_test::findObject(QApplication::activePopupWidget(), remainder.c_str());
    }
    else if (root.size() > 5 && root.find("popup") == 0)
    {
        //popup<N>: the menu N levels below the active popup menu, e.g. popup1 = the menu
        //that opened the active submenu
        int levels = QString::fromStdString(root.substr(5)).toInt();

        QWidget* current = QApplication::activePopupWidget();
        for (int i = 0; i < levels && current; ++i)
        {
            QWidget* parent_menu = nullptr;
            for (auto w : QApplication::topLevelWidgets())
            {
                auto menu = dynamic_cast<QMenu*>(w);
                if (!menu || !menu->isVisible())
                    continue;

                for (auto a : menu->actions())
                    if (a->menu() == current)
                        parent_menu = menu;
            }
            current = parent_menu;
        }

        if (!current)
            return {FindObjectErrCode::NotFound, nullptr};

        return ui_test::findObject(current, remainder.c_str());
    }
    else if (root == "toplevel")
    {
        //toplevel.<object name>: a visible top-level window, e.g. a non-modal dialog
        if (path.empty())
            return {FindObjectErrCode::NotFound, nullptr};

        QString     name = QString::fromStdString(path.at(0));
        std::string rest = Utils::String::compress(std::vector<std::string>(path.begin() + 1, path.end()),
                                                   RTCommand::ObjectPathSeparator);

        for (auto w : QApplication::topLevelWidgets())
            if (w->isVisible() && w->objectName() == name)
                return ui_test::findObject(w, rest.c_str());

        return {FindObjectErrCode::NotFound, nullptr};
    }
    else if (root == "focus")
    {
        //the widget currently holding keyboard focus - reaches input widgets of
        //dialogs which do not name their children (e.g. QInputDialog)
        return ui_test::findObject(QApplication::focusWidget(), remainder.c_str());
    }

    return {FindObjectErrCode::NotFound, nullptr};
}
