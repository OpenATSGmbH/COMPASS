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

#include "ievaluiprovider.h"

class EvaluationManager;

/**
 * Opens the evaluation dialogs for UI code below the evaluation layer (target list, "Target Usage" menus).
 * - owned by the UI host (MainWindow), keeps no state besides the manager
 * - the dialogs are created on demand and destroyed when closed
 */
class EvaluationUIProvider : public IEvalUIProvider
{
public:
    EvaluationUIProvider(EvaluationManager& eval_man);
    virtual ~EvaluationUIProvider() = default;

    void editTargetFilter(dbContent::TargetModel& model, QWidget* parent) override final;
    bool editTimestampConditions(QWidget* parent) override final;
    bool editExcludedTimeWindows(const std::string& utns,
                                 Utils::TimeWindowCollection& time_windows,
                                 QWidget* parent) override final;
    bool editExcludedRequirements(const std::string& utns,
                                  std::set<std::string>& selected_requirements,
                                  const std::set<std::string>& all_requirements,
                                  std::string& comment,
                                  QWidget* parent) override final;

private:
    EvaluationManager& eval_man_;
};
