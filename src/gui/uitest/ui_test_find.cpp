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

#include "ui_test_find.h"

#include <QApplication>
#include <QDialog>
#include <QMainWindow>

namespace ui_test
{

/**
 * Returns the application's main window.
 */
QMainWindow* mainWindow()
{
    for (auto win : qApp->topLevelWidgets())
    {
        auto mw = dynamic_cast<QMainWindow*>(win);
        if (mw)
            return mw;
    }
    return nullptr;
}

/**
 * Returns the currently active modal dialog.
 */
QDialog* activeDialog()
{
    QWidget* w = qApp->activeModalWidget();
    if (!w)
        return nullptr;

    QDialog* dlg = dynamic_cast<QDialog*>(w);
    if (!dlg)
        return nullptr;

    return dlg;
}

} // namespace ui_test
