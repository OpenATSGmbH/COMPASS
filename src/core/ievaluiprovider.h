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

#include <set>
#include <string>

class QWidget;

namespace dbContent
{
class TargetModel;
}

namespace Utils
{
class TimeWindowCollection;
}

/**
 * The evaluation dialogs that UI code below the evaluation layer opens (target list, "Target Usage" menus).
 * Implemented by EvaluationUIProvider, created by the UI host (MainWindow) and passed to the target list and the
 * report menus (EvaluationResultMenus); data classes never hold it.
 * - each dialog is created on demand and runs modally, nothing is kept
 * - the excluded time windows and requirements are returned, the caller applies them to the target model
 */
class IEvalUIProvider
{
public:
    virtual ~IEvalUIProvider() = default;

    // return true if accepted (resp. changed)
    virtual void editTargetFilter(dbContent::TargetModel& model, QWidget* parent) = 0;
    virtual bool editTimestampConditions(QWidget* parent) = 0; // saves the conditions if changed
    virtual bool editExcludedTimeWindows(const std::string& utns,
                                         Utils::TimeWindowCollection& time_windows,
                                         QWidget* parent) = 0;
    virtual bool editExcludedRequirements(const std::string& utns,
                                          std::set<std::string>& selected_requirements,
                                          const std::set<std::string>& all_requirements,
                                          std::string& comment,
                                          QWidget* parent) = 0;
};
