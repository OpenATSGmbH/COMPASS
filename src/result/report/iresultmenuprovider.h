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

class TaskResult;

class QMenu;
class QWidget;

namespace ResultReport
{

class SectionContentTable;

/**
 * Builds the result specific entries of the report table menus, registered per task result type by the UI host
 * (ReportWidget::setMenuProvider()).
 * - the report table widget asks it for the entries of its context menu and its options menu
 * - the task result provides the operations and the state, the provider builds the entries on each call
 * - not called for locked tables
 */
class IResultMenuProvider
{
public:
    virtual ~IResultMenuProvider() = default;

    // entries of the context menu of a table row, false = no context menu
    virtual bool addRowEntries(QMenu& menu,
                               TaskResult& result,
                               SectionContentTable& table,
                               unsigned int row,
                               QWidget* dialog_parent) = 0;

    // entries of the options menu of a table
    virtual void addTableEntries(QMenu& menu,
                                 TaskResult& result,
                                 SectionContentTable& table,
                                 QWidget* dialog_parent) = 0;
};

}
