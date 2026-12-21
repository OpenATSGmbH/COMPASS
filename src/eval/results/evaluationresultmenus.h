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

#include "report/iresultmenuprovider.h"

class EvaluationManager;
class EvaluationTaskResult;
class IEvalUIProvider;

/**
 * Builds the evaluation entries of the report table menus, registered for evaluation results by the UI host.
 * - row menus of the "Sector Targets" tables and the evaluation target table: full UTN, surrounding data,
 *   requirement links, target usage (dialogs through the evaluation UI provider)
 * - options menu of the evaluation target table: shown interest factors
 * - built from the operations and state of EvaluationTaskResult on each call, nothing is kept
 */
class EvaluationResultMenus : public ResultReport::IResultMenuProvider
{
public:
    EvaluationResultMenus(EvaluationManager& eval_man,
                          IEvalUIProvider& eval_ui);
    virtual ~EvaluationResultMenus() = default;

    bool addRowEntries(QMenu& menu,
                       TaskResult& result,
                       ResultReport::SectionContentTable& table,
                       unsigned int row,
                       QWidget* dialog_parent) override final;
    void addTableEntries(QMenu& menu,
                         TaskResult& result,
                         ResultReport::SectionContentTable& table,
                         QWidget* dialog_parent) override final;

private:
    void addShowEntries(QMenu& menu, EvaluationTaskResult& result, unsigned int utn);
    void addRequirementLinkMenu(QMenu& menu, EvaluationTaskResult& result, unsigned int utn);
    void addInterestMenu(QMenu& menu, EvaluationTaskResult& result);

    EvaluationManager& eval_man_;
    IEvalUIProvider&   eval_ui_;
};
