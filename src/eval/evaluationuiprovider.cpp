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

#include "evaluationuiprovider.h"
#include "evaluationmanager.h"
#include "evaluationtargetfilterdialog.h"
#include "evaluationtimestampconditionsdialog.h"
#include "evaluationtargetexcludedtimewindowsdialog.h"
#include "evaluationtargetexcludedrequirementsdialog.h"

#include <QDialog>

/**
 */
EvaluationUIProvider::EvaluationUIProvider(EvaluationManager& eval_man)
:   eval_man_(eval_man)
{
}

/**
 */
void EvaluationUIProvider::editTargetFilter(dbContent::TargetModel& model, QWidget* parent)
{
    EvaluationTargetFilterDialog dialog(eval_man_.targetFilter(), model, parent);
    dialog.exec();
}

/**
 * Edits the global timestamp conditions and saves them if something changed.
 */
bool EvaluationUIProvider::editTimestampConditions(QWidget* parent)
{
    EvaluationTimestampConditionsDialog dialog(eval_man_, parent);
    dialog.exec();

    if (!dialog.somethingChangedFlag())
        return false;

    eval_man_.saveTimeConstraints();

    return true;
}

/**
 */
bool EvaluationUIProvider::editExcludedTimeWindows(const std::string& utns,
                                                   Utils::TimeWindowCollection& time_windows,
                                                   QWidget* parent)
{
    EvaluationTargetExcludedTimeWindowsDialog dialog(eval_man_.dbContentManager(), utns, time_windows, parent);

    return dialog.exec() != QDialog::Rejected;
}

/**
 */
bool EvaluationUIProvider::editExcludedRequirements(const std::string& utns,
                                                    std::set<std::string>& selected_requirements,
                                                    const std::set<std::string>& all_requirements,
                                                    std::string& comment,
                                                    QWidget* parent)
{
    EvaluationTargetExcludedRequirementsDialog dialog(utns, selected_requirements, all_requirements, comment, parent);

    if (dialog.exec() == QDialog::Rejected)
        return false;

    selected_requirements = dialog.selectedRequirements();
    comment               = dialog.comment();

    return true;
}
