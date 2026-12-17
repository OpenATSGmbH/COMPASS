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

#include "toolboxwidget.h"

#include <QItemSelection>

#include <set>

#include <boost/date_time/posix_time/ptime.hpp>

class DBContentManager;
class FilterField;
class IEvalUIProvider;

class QTableView;
class QSortFilterProxyModel;

class QMenu;

namespace Utils
{
    class TimeWindowCollection;
}

namespace dbContent 
{

class Target;
class TargetModel;

/**
 */
class TargetListWidget : public ToolBoxWidget
{
    Q_OBJECT

public slots:
    void evalUseAllSlot();
    void evalUseNoneSlot();
    void evalFilterSlot();

    void evalEditGlobalExcludeTimeWindowsSlot();

    void clearAllCommentsSlot();
    void evalClearAllExcludeTimeWindowsSlot();
    void evalClearAllExcludeRequirementsSlot();

    void customContextMenuSlot(const QPoint& p);
    void showSurroundingDataSlot ();

    //per-target
    void clearSelectedTargetsCommentsSlot();
    void evalUseSelectedTargetsSlot();
    void evalDisableSelectedTargetsSlot();
    void evalClearTargetsExcludeTimeWindowsSlot();
    void evalClearTargetsExcludeRequirementsSlot();
    void evalExcludeTimeWindowsTargetSlot();
    void evalExcludeRequirementsTargetSlot();

    //void currentRowChanged(const QModelIndex& current, const QModelIndex& previous);
    void selectionChanged(const QItemSelection& selected, const QItemSelection& deselected);
    void filterChangedSlot(const QString& text);

    void loadingDoneSlot();

public:
    TargetListWidget(TargetModel& model,
                     DBContentManager& dbcont_manager,
                     IEvalUIProvider& eval_ui);
    virtual ~TargetListWidget() {};

    //ToolBoxWidget
    QIcon toolIcon() const override final;
    std::string toolName() const override final;
    std::string toolInfo() const override final;
    std::vector<std::string> toolLabels() const override final;
    int defaultWidthPercent() const override final;
    void addToConfigMenu(QMenu* menu) override final;
    void addToToolBar(QToolBar* tool_bar) override final;
    void loadingStarted() override final;
    void loadingDone() override final;

    void resizeColumnsToContents();
    void clearFilter();

    // "Target Usage" menus, also for other UIs (e.g. the evaluation report): need no widget instance
    static void createTargetEvalMenu(QMenu& menu,
                                     TargetModel& model,
                                     DBContentManager& dbcont_man,
                                     IEvalUIProvider& eval_ui,
                                     QWidget* dialog_parent,
                                     const std::set<unsigned int>& utns,
                                     bool check_utns = false);
    static void createTargetEvalMenu(QMenu& menu,
                                     TargetModel& model,
                                     DBContentManager& dbcont_man,
                                     IEvalUIProvider& eval_ui,
                                     QWidget* dialog_parent,
                                     const Target& target,
                                     const std::string& req_name);
protected:
    void showMainColumns(bool show);
    void showEvalColumns(bool show);
    void showDurationColumns(bool show);
    void showModeACColumns(bool show);
    void showModeSColumns(bool show);
    void showADSBColumns(bool show);

    void clearSelectedTargetsComments(const std::set<unsigned int>& utns);

    // actions of the "Target Usage" menus, the table follows the model's change signals
    static void evalUseSelectedTargets(TargetModel& model,
                                       const std::set<unsigned int>& utns);
    static void evalDisableSelectedTargets(TargetModel& model,
                                           const std::set<unsigned int>& utns);
    static void evalClearTargetsExcludeTimeWindows(TargetModel& model,
                                                   const std::set<unsigned int>& utns);
    static void evalClearTargetsExcludeRequirements(TargetModel& model,
                                                    const std::set<unsigned int>& utns);
    static void evalExcludeTimeWindowsTarget(TargetModel& model,
                                             DBContentManager& dbcont_man,
                                             IEvalUIProvider& eval_ui,
                                             QWidget* dialog_parent,
                                             const std::set<unsigned int>& utns,
                                             const Utils::TimeWindowCollection* exclude_windows = nullptr);
    static void evalExcludeRequirementsTarget(TargetModel& model,
                                              DBContentManager& dbcont_man,
                                              IEvalUIProvider& eval_ui,
                                              QWidget* dialog_parent,
                                              const std::set<unsigned int>& utns,
                                              const std::set<std::string>* exclude_requirements = nullptr);

    static void evalExcludeTimeWindowTarget(TargetModel& model,
                                            DBContentManager& dbcont_man,
                                            IEvalUIProvider& eval_ui,
                                            QWidget* dialog_parent,
                                            const Target& target);
    static void evalExcludeRequirementTarget(TargetModel& model,
                                             DBContentManager& dbcont_man,
                                             IEvalUIProvider& eval_ui,
                                             QWidget* dialog_parent,
                                             const Target& target,
                                             const std::string& req_name);
    static void evalExcludeAllRequirementsTarget(TargetModel& model,
                                                 DBContentManager& dbcont_man,
                                                 IEvalUIProvider& eval_ui,
                                                 QWidget* dialog_parent,
                                                 const Target& target);

    TargetModel& model_;
    DBContentManager& dbcont_manager_;
    IEvalUIProvider& eval_ui_;

    QTableView* table_view_{nullptr};
    QSortFilterProxyModel* proxy_model_{nullptr};
    FilterField* filter_field_{nullptr};

    bool filter_changing_ = false; // filter is being applied => selection changes don't reach the views

    std::set<unsigned int> selectedUTNs() const;
};

};
