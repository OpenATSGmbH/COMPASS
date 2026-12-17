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

#include "evaluationresultmenus.h"
#include "evaluationtaskresult.h"
#include "evaluationmanager.h"
#include "evaluationdata.h"
#include "results/base/joined.h"

#include "report/sectioncontenttable.h"

#include "ievaluiprovider.h"
#include "dbcontentmanager.h"
#include "targetmodel.h"
#include "targetlistwidget.h"

#include "logger.h"
#include "traced_assert.h"

#include <QMenu>
#include <QWidgetAction>
#include <QCheckBox>
#include <QHBoxLayout>
#include <QPushButton>
#include <QImage>
#include <QPixmap>
#include <QIcon>

namespace
{

/**
 * Action of a requirement link, with the interest factor in its text and its color as icon.
 */
QAction* interestFactorAction(const Evaluation::RequirementSumResultID& id,
                              double interest_factor)
{
    QColor      color = EvaluationTargetData::bgColorForInterestFactorRequirement(interest_factor);
    std::string name  = EvaluationTargetData::stringForInterestFactor(id, interest_factor);

    QAction* action = new QAction(QString::fromStdString(name));

    QImage img(16, 16, QImage::Format_ARGB32);
    img.fill(color);
    QIcon icon = QIcon(QPixmap::fromImage(img));

    action->setIcon(icon);

    return action;
}

}

/**
 */
EvaluationResultMenus::EvaluationResultMenus(EvaluationManager& eval_man,
                                             IEvalUIProvider& eval_ui)
:   eval_man_(eval_man)
,   eval_ui_ (eval_ui)
{
}

/**
 * Row entries of the "Sector Targets" tables and the evaluation target table, no menu for the other tables.
 */
bool EvaluationResultMenus::addRowEntries(QMenu& menu,
                                          TaskResult& result,
                                          ResultReport::SectionContentTable& table,
                                          unsigned int row,
                                          QWidget* dialog_parent)
{
    auto eval_result = dynamic_cast<EvaluationTaskResult*>(&result);
    traced_assert(eval_result);

    if (table.name() == EvaluationRequirementResult::Joined::SectorTargetsTableName)
    {
        //target table in joined result section
        auto req_name = eval_result->requirementNameForTable(table);
        auto utn      = eval_result->utnForRow(table, row);

        loginf << "context menu requested for utn " << utn;

        if (eval_result->hasCalculator() && !eval_result->isLocked())
        {
            addShowEntries(menu, *eval_result, utn);

            auto  usage_menu = menu.addMenu("Target Usage");
            auto& dbcont_man = eval_man_.dbContentManager();

            dbContent::TargetListWidget::createTargetEvalMenu(*usage_menu,
                                                              *dbcont_man.targetModel(),
                                                              dbcont_man,
                                                              eval_ui_,
                                                              dialog_parent,
                                                              eval_result->target(utn),
                                                              req_name);
        }

        //@TODO: jump to requirement

        return true;
    }
    else if (table.name() == EvaluationData::TargetsTableName)
    {
        //evaluation target table
        auto utn = eval_result->utnForRow(table, row);

        loginf << "context menu requested for utn " << utn;

        if (eval_result->hasCalculator() && !eval_result->isLocked())
            addShowEntries(menu, *eval_result, utn);

        //no harm showing this one in locked state
        addRequirementLinkMenu(menu, *eval_result, utn);

        if (eval_result->hasCalculator() && !eval_result->isLocked())
        {
            auto  usage_menu = menu.addMenu("Target Usage");
            auto& dbcont_man = eval_man_.dbContentManager();

            dbContent::TargetListWidget::createTargetEvalMenu(*usage_menu,
                                                              *dbcont_man.targetModel(),
                                                              dbcont_man,
                                                              eval_ui_,
                                                              dialog_parent,
                                                              { utn },
                                                              true);
        }

        return true;
    }

    return false;
}

/**
 * Options menu entries of the evaluation target table.
 */
void EvaluationResultMenus::addTableEntries(QMenu& menu,
                                            TaskResult& result,
                                            ResultReport::SectionContentTable& table,
                                            QWidget* dialog_parent)
{
    auto eval_result = dynamic_cast<EvaluationTaskResult*>(&result);
    traced_assert(eval_result);

    if (!eval_result->hasCalculator())
        return;

    if (table.name() == EvaluationData::TargetsTableName)
        addInterestMenu(menu, *eval_result);
}

/**
 */
void EvaluationResultMenus::addShowEntries(QMenu& menu, EvaluationTaskResult& result, unsigned int utn)
{
    auto result_ptr = &result;

    auto action_show_utn = menu.addAction("Show Full UTN");
    QObject::connect(action_show_utn, &QAction::triggered, [ result_ptr, utn ] () { result_ptr->showFullUTN(utn); });

    auto action_show_data = menu.addAction("Show Surrounding Data");
    QObject::connect(action_show_data, &QAction::triggered, [ result_ptr, utn ] () { result_ptr->showSurroundingData(utn); });
}

/**
 * Adds the submenu "Jump to Requirement" with the active interest factors of the target.
 */
void EvaluationResultMenus::addRequirementLinkMenu(QMenu& menu, EvaluationTaskResult& result, unsigned int utn)
{
    auto ifactors = result.activeInterestFactors(utn);

    if (ifactors.empty())
        return;

    auto req_menu   = menu.addMenu("Jump to Requirement");
    auto result_ptr = &result;

    for (const auto& ifactor : ifactors)
    {
        const auto& id = ifactor.first;

        QAction* action = interestFactorAction(id, ifactor.second);

        req_menu->addAction(action);

        QObject::connect(action, &QAction::triggered, [ result_ptr, id, utn ] () { result_ptr->jumpToRequirement(id, utn, true); });
    }
}

/**
 * Adds the submenu "Edit Shown Interest Factors", built on each call and owned by the given menu.
 * Notice: check boxes in widget actions => the menu stays open while toggling.
 */
void EvaluationResultMenus::addInterestMenu(QMenu& menu, EvaluationTaskResult& result)
{
    if (result.interestSwitches().empty())
        return;

    auto interest_menu = menu.addMenu("Edit Shown Interest Factors");
    auto result_ptr    = &result;

    auto w      = new QWidget;
    auto layout = new QHBoxLayout;

    w->setLayout(layout);

    auto button_all  = new QPushButton("All");
    auto button_none = new QPushButton("None");

    layout->addWidget(button_all);
    layout->addWidget(button_none);
    layout->addStretch(1);

    auto wa = new QWidgetAction(interest_menu);
    wa->setDefaultWidget(w);

    interest_menu->addAction(wa);

    std::map<std::string, QCheckBox*> interest_boxes;

    for (const auto& ife : result.interestSwitches())
    {
        std::string req_name = ife.first;

        auto wa = new QWidgetAction(interest_menu);
        auto cb = new QCheckBox(QString::fromStdString(req_name));

        cb->setChecked(ife.second);

        wa->setDefaultWidget(cb);
        interest_menu->addAction(wa);

        auto clickCB = [ result_ptr, req_name ] (bool ok)
        {
            result_ptr->setInterestFactorEnabled(req_name, ok);
        };

        QObject::connect(cb, &QCheckBox::toggled, clickCB);

        interest_boxes[ req_name ] = cb;
    }

    // all / none: switches all factors, then shows the switches in the check boxes
    auto buttonCB = [ result_ptr, interest_boxes ] (bool ok)
    {
        result_ptr->setInterestFactorsEnabled(ok);

        for (const auto& ife : result_ptr->interestSwitches())
        {
            auto cb = interest_boxes.at(ife.first);

            cb->blockSignals(true);
            cb->setChecked(ife.second);
            cb->blockSignals(false);
        }
    };

    QObject::connect(button_all , &QPushButton::pressed, [ = ] () { buttonCB(true);  });
    QObject::connect(button_none, &QPushButton::pressed, [ = ] () { buttonCB(false); });
}
