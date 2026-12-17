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


#include "targetlistwidget.h"
#include "targetmodel.h"

#include "ievalprovider.h"
#include "ievaluiprovider.h"
#include "dbcontentmanager.h"
#include "dbcontentdataengine.h"

#include "filterfield.h"
#include "files.h"
#include "logger.h"
#include "stringconv.h"

#include <QTableView>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QSortFilterProxyModel>
#include <QMenu>
#include <QApplication>
#include <QThread>
#include <QToolBar>
#include <QMessageBox>
#include <QTimer>
#include <QLineEdit>
#include <QToolButton>
#include <QRegExp>

using namespace std;
using namespace Utils;

namespace
{

/**
 * Sorts the target table and lists only the targets whose filter columns (TargetModel::filterColumns()) match
 * the filter, also while these columns are hidden (other columns as times or counts would match almost any number).
 */
class TargetFilterProxyModel : public QSortFilterProxyModel
{
public:
    TargetFilterProxyModel(dbContent::TargetModel& model, QObject* parent)
    :   QSortFilterProxyModel(parent)
    ,   model_               (model)
    {
        setSourceModel(&model_);
    }

protected:
    /**
    */
    bool filterAcceptsRow(int source_row, const QModelIndex& source_parent) const override
    {
        const QRegExp filter = filterRegExp();

        if (filter.isEmpty())
            return true;

        for (int col : model_.filterColumns())
        {
            const QModelIndex index = model_.index(source_row, col, source_parent);

            if (model_.data(index).toString().contains(filter))
                return true;
        }

        return false;
    }

private:
    dbContent::TargetModel& model_;
};

}

namespace dbContent
{

TargetListWidget::TargetListWidget(TargetModel& model,
                                   DBContentManager& dbcont_manager,
                                   IEvalUIProvider& eval_ui)
    : ToolBoxWidget(), model_(model), dbcont_manager_(dbcont_manager), eval_ui_(eval_ui)
{
    QVBoxLayout* main_layout = new QVBoxLayout();

    // table
    proxy_model_ = new TargetFilterProxyModel(model_, this);
    proxy_model_->setFilterCaseSensitivity(Qt::CaseInsensitive);

    table_view_ = new QTableView();
    table_view_->setObjectName("target_table");
    table_view_->setModel(proxy_model_);
    table_view_->setSortingEnabled(true);
    table_view_->sortByColumn(0, Qt::AscendingOrder);
    table_view_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_view_->setSelectionMode(QAbstractItemView::ExtendedSelection);
table_view_->setFocusPolicy(Qt::StrongFocus);
table_view_->setVerticalScrollMode(QAbstractItemView::ScrollPerItem);
    table_view_->horizontalHeader()->resizeSections(QHeaderView::ResizeToContents);
    table_view_->horizontalHeader()->setMaximumSectionSize(300);
    //table_view_->setIconSize(QSize(24, 24));
    table_view_->setContextMenuPolicy(Qt::CustomContextMenu);
    table_view_->setWordWrap(true);
    table_view_->reset();
    // update done later

    connect(table_view_, &QTableView::customContextMenuRequested,
            this, &TargetListWidget::customContextMenuSlot);

    // connect(table_view_->selectionModel(), &QItemSelectionModel::currentRowChanged,
    //         this, &TargetListWidget::currentRowChanged);

    connect(table_view_->selectionModel(), &QItemSelectionModel::selectionChanged,
            this, &TargetListWidget::selectionChanged);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();

    // filter: lists only the targets whose UTN, comment, category or identification matches
    filter_field_ = new FilterField(table_view_, "targets", this);

    connect(filter_field_, &FilterField::filterChangedSignal, this, &TargetListWidget::filterChangedSlot);

    // the table follows the target changes, also those from other UIs (e.g. the evaluation report)
    connect(&model_, &TargetModel::modelReset, this, &TargetListWidget::resizeColumnsToContents);
    connect(&model_, &TargetModel::targetInfoChangedSignal, this, &TargetListWidget::resizeColumnsToContents);
    connect(&model_, &TargetModel::targetEvalUsageChangedSignal, this, &TargetListWidget::resizeColumnsToContents);
    connect(&model_, &TargetModel::targetEvalFullChangeSignal, this, &TargetListWidget::resizeColumnsToContents);

    // the filter belongs to the closed data
    connect(&dbcont_manager_, &DBContentManager::databaseClosedSignal, this, &TargetListWidget::clearFilter);

    QHBoxLayout* filter_layout = new QHBoxLayout();
    filter_layout->addWidget(filter_field_->edit(), 1);
    filter_layout->addWidget(filter_field_->button(), 0, Qt::AlignRight); // stays right while the field is closed

    main_layout->addLayout(filter_layout);
    main_layout->addWidget(table_view_);

    setLayout(main_layout);

    showMainColumns(model_.showMainColumns());
    showEvalColumns(model_.showEvalColumns());
    showDurationColumns(model_.showDurationColumns());
    showModeSColumns(model_.showModeSColumns());
    showModeACColumns(model_.showModeACColumns());
    showADSBColumns(model_.showADSBColumns());
}

/**
 */
QIcon TargetListWidget::toolIcon() const
{
    return Utils::Files::IconProvider::getIcon("targets.png");
}

/**
 */
std::string TargetListWidget::toolName() const 
{
    return "Targets";
}

/**
 */
std::string TargetListWidget::toolInfo() const 
{
    return "Targets";
}

/**
 */
std::vector<std::string> TargetListWidget::toolLabels() const 
{
    return { "Targets" };
}

/**
 */
int TargetListWidget::defaultWidthPercent() const
{
    return 50;
}

/**
 */
void TargetListWidget::addToConfigMenu(QMenu* menu) 
{
    QAction* clear_action = menu->addAction("Clear All Comments");
    connect (clear_action, &QAction::triggered, this, &TargetListWidget::clearAllCommentsSlot);

    QMenu* column_menu = menu->addMenu("Edit Columns");

    // auto main_cols_action = column_menu->addAction("Main");
    // main_cols_action->setCheckable(true);
    // main_cols_action->setChecked(model_.showMainColumns());

    // connect(main_cols_action, &QAction::toggled, this, &TargetListWidget::showMainColumns);
    // connect(main_cols_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    auto eval_cols_action = column_menu->addAction("Eval Details");
    eval_cols_action->setCheckable(true);
    eval_cols_action->setChecked(model_.showEvalColumns());

    connect(eval_cols_action, &QAction::toggled, this, &TargetListWidget::showEvalColumns);
    connect(eval_cols_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    auto dur_cols_action = column_menu->addAction("Duration");
    dur_cols_action->setCheckable(true);
    dur_cols_action->setChecked(model_.showDurationColumns());

    connect(dur_cols_action, &QAction::toggled, this, &TargetListWidget::showDurationColumns);
    connect(dur_cols_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    auto mode_s_cols_action = column_menu->addAction("Mode S");
    mode_s_cols_action->setCheckable(true);
    mode_s_cols_action->setChecked(model_.showModeSColumns());

    connect(mode_s_cols_action, &QAction::toggled, this, &TargetListWidget::showModeSColumns);
    connect(mode_s_cols_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    auto mode_ac_cols_action = column_menu->addAction("Mode A/C");
    mode_ac_cols_action->setCheckable(true);
    mode_ac_cols_action->setChecked(model_.showModeACColumns());

    connect(mode_ac_cols_action, &QAction::toggled, this, &TargetListWidget::showModeACColumns);
    connect(mode_ac_cols_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    auto mode_adsb_action = column_menu->addAction("ADS-B");
    mode_adsb_action->setCheckable(true);
    mode_adsb_action->setChecked(model_.showModeACColumns());

    connect(mode_adsb_action, &QAction::toggled, this, &TargetListWidget::showADSBColumns);
    connect(mode_adsb_action, &QAction::toggled, this, &TargetListWidget::toolsChangedSignal);

    menu->addSeparator();

    QMenu* eval_menu = menu->addMenu("Evaluation");

    QAction* all_action = eval_menu->addAction("Use All Targets");
    connect (all_action, &QAction::triggered, this, &TargetListWidget::evalUseAllSlot);

    QAction* none_action = eval_menu->addAction("Disable All Targets");
    connect (none_action, &QAction::triggered, this, &TargetListWidget::evalUseNoneSlot);

    QAction* filter_action = eval_menu->addAction("Filter Usage ...");
    connect (filter_action, &QAction::triggered, this, &TargetListWidget::evalFilterSlot);

    eval_menu->addSeparator();

    QAction* tw_action = eval_menu->addAction("Clear All Targets Excluded Time Windows");
    connect (tw_action, &QAction::triggered, this, &TargetListWidget::evalClearAllExcludeTimeWindowsSlot);

    QAction* req_action = eval_menu->addAction("Clear All Targets Excluded Requirements");
    connect (req_action, &QAction::triggered, this, &TargetListWidget::evalClearAllExcludeRequirementsSlot);

    eval_menu->addSeparator();

    QAction* exlcude_tw_action = eval_menu->addAction("Edit Global Excluded Time Windows ...");
    connect (exlcude_tw_action, &QAction::triggered, this, &TargetListWidget::evalEditGlobalExcludeTimeWindowsSlot);
}

/**
 */
void TargetListWidget::addToToolBar(QToolBar* tool_bar)
{
    // auto main_cols_action = tool_bar->addAction("M");
    // main_cols_action->setCheckable(true);
    // main_cols_action->setChecked(model_.showMainColumns());
    // main_cols_action->setToolTip("Show Main Information");

    // connect(main_cols_action, &QAction::toggled, this, &TargetListWidget::showMainColumns);

    auto eval_cols_action = tool_bar->addAction("Eval Details");
    eval_cols_action->setCheckable(true);
    eval_cols_action->setChecked(model_.showEvalColumns());
    eval_cols_action->setToolTip("Show Evaluation Columns");

    connect(eval_cols_action, &QAction::toggled, this, &TargetListWidget::showEvalColumns);

    auto dur_cols_action = tool_bar->addAction("Duration");
    dur_cols_action->setCheckable(true);
    dur_cols_action->setChecked(model_.showDurationColumns());
    dur_cols_action->setToolTip("Show Duration Columns");

    connect(dur_cols_action, &QAction::toggled, this, &TargetListWidget::showDurationColumns);

    auto mode_s_cols_action = tool_bar->addAction("Mode S");
    mode_s_cols_action->setCheckable(true);
    mode_s_cols_action->setChecked(model_.showModeSColumns());
    mode_s_cols_action->setToolTip("Show Mode S Columns");

    connect(mode_s_cols_action, &QAction::toggled, this, &TargetListWidget::showModeSColumns);

    auto mode_ac_cols_action = tool_bar->addAction("Mode A/C");
    mode_ac_cols_action->setCheckable(true);
    mode_ac_cols_action->setChecked(model_.showModeACColumns());
    mode_ac_cols_action->setToolTip("Show Mode A/C Columns");

    connect(mode_ac_cols_action, &QAction::toggled, this, &TargetListWidget::showModeACColumns);

    auto mode_adsb_action = tool_bar->addAction("ADS-B");
    mode_adsb_action->setCheckable(true);
    mode_adsb_action->setChecked(model_.showModeACColumns());
    mode_adsb_action->setToolTip("Show ADS-B Columns");

    connect(mode_adsb_action, &QAction::toggled, this, &TargetListWidget::showADSBColumns);
}

/**
 */
void TargetListWidget::loadingStarted()
{
    table_view_->setEnabled(false);
}

/**
 */
void TargetListWidget::loadingDone()
{
    table_view_->setEnabled(true);
}

void TargetListWidget::resizeColumnsToContents()
{
    loginf;

    table_view_->resizeColumnsToContents();
}

void TargetListWidget::evalUseAllSlot()
{
    model_.setAllUseTargets(true);
}

void TargetListWidget::evalUseNoneSlot()
{
    model_.setAllUseTargets(false);
}

void TargetListWidget::evalFilterSlot()
{
    loginf;

    eval_ui_.editTargetFilter(model_, this);
}

void TargetListWidget::clearAllCommentsSlot()
{
    model_.clearAllTargetComments();

    resizeColumnsToContents();
}

void TargetListWidget::evalClearAllExcludeTimeWindowsSlot()
{
    loginf;

    model_.clearAllEvalExcludeTimeWindows();

    resizeColumnsToContents();
}

void TargetListWidget::evalClearAllExcludeRequirementsSlot()
{
    loginf;

    model_.clearAllEvalExcludeRequirements();

    resizeColumnsToContents();
}

void TargetListWidget::evalEditGlobalExcludeTimeWindowsSlot()
{
    loginf;

    // saves the conditions if changed
    if (eval_ui_.editTimestampConditions(this))
    {
        emit model_.targetEvalFullChangeSignal();

        model_.updateEvalUseColumn();
    }
}

void TargetListWidget::customContextMenuSlot(const QPoint& p)
{
    logdbg;

    traced_assert(table_view_);

    QMenu menu;

    QAction* clear_action = menu.addAction("Clear Comment(s)");
    connect (clear_action, &QAction::triggered, this, &TargetListWidget::clearSelectedTargetsCommentsSlot);

    QAction* show_action = menu.addAction("Show Surrounding Data");
    connect (show_action, &QAction::triggered, this, &TargetListWidget::showSurroundingDataSlot);

    QMenu* eval_menu = menu.addMenu("Evaluation");

    const auto& selected_utns = selectedUTNs();
    createTargetEvalMenu(*eval_menu, model_, dbcont_manager_, eval_ui_, this, selected_utns);

    menu.exec(table_view_->viewport()->mapToGlobal(p));
}

void TargetListWidget::showSurroundingDataSlot ()
{
    auto& dbcont_man = dbcont_manager_;

    std::set<unsigned int> selected_utns = selectedUTNs();

    logdbg << "utns " << String::compress(selected_utns,',');

    dbcont_man.showSurroundingData(selected_utns);
}

/**
 * Adds the evaluation actions for the given targets. Notice: static, the dialogs open over the given parent.
 */
void TargetListWidget::createTargetEvalMenu(QMenu& menu,
                                            TargetModel& model,
                                            DBContentManager& dbcont_man,
                                            IEvalUIProvider& eval_ui,
                                            QWidget* dialog_parent,
                                            const std::set<unsigned int>& utns,
                                            bool check_utns)
{
    bool targets_ok = true;
    if (check_utns)
    {
        for (auto utn : utns)
        {
            if (!model.existsTarget(utn))
            {
                targets_ok = false;
                break;
            }
        }
    }

    auto model_ptr = &model;
    auto man_ptr   = &dbcont_man;
    auto ui_ptr    = &eval_ui;

    QAction* use_action = menu.addAction("Use Target(s)");
    use_action->setEnabled(targets_ok);
    connect (use_action, &QAction::triggered, [ model_ptr, utns ] () { evalUseSelectedTargets(*model_ptr, utns); });

    QAction* nouse_action = menu.addAction("Disable Target(s)");
    nouse_action->setEnabled(targets_ok);
    connect (nouse_action, &QAction::triggered, [ model_ptr, utns ] () { evalDisableSelectedTargets(*model_ptr, utns); });

    menu.addSeparator();

    QAction* tw_action = menu.addAction("Edit Excluded Time Windows");
    tw_action->setEnabled(targets_ok);
    connect (tw_action, &QAction::triggered,
        [ model_ptr, man_ptr, ui_ptr, dialog_parent, utns ] ()
        { evalExcludeTimeWindowsTarget(*model_ptr, *man_ptr, *ui_ptr, dialog_parent, utns); });

    QAction* tw_clear_action = menu.addAction("Clear Excluded Time Windows");
    tw_clear_action->setEnabled(targets_ok);
    connect (tw_clear_action, &QAction::triggered,
        [ model_ptr, utns ] () { evalClearTargetsExcludeTimeWindows(*model_ptr, utns); });

    QAction* req_action = menu.addAction("Edit Excluded Requirements");
    req_action->setEnabled(targets_ok);
    connect (req_action, &QAction::triggered,
        [ model_ptr, man_ptr, ui_ptr, dialog_parent, utns ] ()
        { evalExcludeRequirementsTarget(*model_ptr, *man_ptr, *ui_ptr, dialog_parent, utns); });

    QAction* req_clear_action = menu.addAction("Clear Excluded Requirements");
    req_clear_action->setEnabled(targets_ok);
    connect (req_clear_action, &QAction::triggered,
        [ model_ptr, utns ] () { evalClearTargetsExcludeRequirements(*model_ptr, utns); });
}

/**
 * Adds the evaluation actions for a target of a requirement result. Notice: static, the dialogs open over the
 * given parent.
 */
void TargetListWidget::createTargetEvalMenu(QMenu& menu,
                                            TargetModel& model,
                                            DBContentManager& dbcont_man,
                                            IEvalUIProvider& eval_ui,
                                            QWidget* dialog_parent,
                                            const Target& target,
                                            const std::string& req_name)
{
    bool  target_ok        = model.existsTarget(target.utn_);
    auto  target_ptr       = &target;
    auto  model_ptr        = &model;
    auto  man_ptr          = &dbcont_man;
    auto  ui_ptr           = &eval_ui;
    auto& eval_man         = dbcont_man.evalProvider();
    auto  all_requirements = eval_man.hasCurrentStandard() ? eval_man.currentRequirementNames() : std::set<std::string>();
    bool  has_requirement  = all_requirements.count(req_name) > 0;
    bool  has_timewin      = !target.timeBegin().is_not_a_date_time() &&
                             !target.timeEnd().is_not_a_date_time();

    QAction* tw_action = menu.addAction("Exclude Time Window");
    tw_action->setEnabled(target_ok && has_timewin);
    connect (tw_action, &QAction::triggered,
        [ model_ptr, man_ptr, ui_ptr, dialog_parent, target_ptr ] ()
        { evalExcludeTimeWindowTarget(*model_ptr, *man_ptr, *ui_ptr, dialog_parent, *target_ptr); });

    QAction* req_action = menu.addAction("Exclude From Requirement '" + QString::fromStdString(req_name) + "'");
    req_action->setEnabled(target_ok && has_requirement);
    connect (req_action, &QAction::triggered,
        [ model_ptr, man_ptr, ui_ptr, dialog_parent, target_ptr, req_name ] ()
        { evalExcludeRequirementTarget(*model_ptr, *man_ptr, *ui_ptr, dialog_parent, *target_ptr, req_name); });

    QAction* req_all_action = menu.addAction("Exclude From All Requirements");
    req_all_action->setEnabled(target_ok);
    connect (req_all_action, &QAction::triggered,
        [ model_ptr, man_ptr, ui_ptr, dialog_parent, target_ptr ] ()
        { evalExcludeAllRequirementsTarget(*model_ptr, *man_ptr, *ui_ptr, dialog_parent, *target_ptr); });
}

void TargetListWidget::clearSelectedTargetsComments(const std::set<unsigned int>& utns)
{
    loginf;

    model_.setTargetComment(utns, "");
}

void TargetListWidget::evalUseSelectedTargets(TargetModel& model,
                                              const std::set<unsigned int>& utns)
{
    loginf;

    model.setEvalUseTarget(utns, true);
}

void TargetListWidget::evalDisableSelectedTargets(TargetModel& model,
                                                  const std::set<unsigned int>& utns)
{
    loginf;

    model.setEvalUseTarget(utns, false);
}

void TargetListWidget::evalClearTargetsExcludeTimeWindows(TargetModel& model,
                                                          const std::set<unsigned int>& utns)
{
    loginf;

    model.clearEvalExcludeTimeWindows(utns);
}

void TargetListWidget::evalClearTargetsExcludeRequirements(TargetModel& model,
                                                           const std::set<unsigned int>& utns)
{
    loginf;

    model.clearEvalExcludeRequirements(utns);
}

void TargetListWidget::evalExcludeTimeWindowsTarget(TargetModel& model,
                                                    DBContentManager& dbcont_man,
                                                    IEvalUIProvider& eval_ui,
                                                    QWidget* dialog_parent,
                                                    const std::set<unsigned int>& utns,
                                                    const Utils::TimeWindowCollection* exclude_windows)
{
    loginf;

    Utils::TimeWindowCollection filtered_time_windows;

    // collect all time windows from all targets
    for (auto utn : utns)
    {
        traced_assert(dbcont_man.existsTarget(utn));

        auto& target = dbcont_man.target(utn);

        for (auto& tw : target.evalExcludedTimeWindows())
        {
            if (!filtered_time_windows.contains(tw))
                filtered_time_windows.add(tw);
        }
    }

    // add externally provided time windows
    if (exclude_windows)
    {
        for (const auto& tw : *exclude_windows)
        {
            if (!filtered_time_windows.contains(tw))
                filtered_time_windows.add(tw);
        }
    }

    if (!eval_ui.editExcludedTimeWindows(String::compress(utns, ','), filtered_time_windows, dialog_parent))
        return;

    // set time windows for all targets
    model.setEvalExcludeTimeWindows(utns, filtered_time_windows);
}

void TargetListWidget::evalExcludeRequirementsTarget(TargetModel& model,
                                                     DBContentManager& dbcont_man,
                                                     IEvalUIProvider& eval_ui,
                                                     QWidget* dialog_parent,
                                                     const std::set<unsigned int>& utns,
                                                     const std::set<std::string>* exclude_requirements)
{
    loginf;

    auto& eval_man = dbcont_man.evalProvider();

    if (!eval_man.hasCurrentStandard())
    {
        QMessageBox m_warning(QMessageBox::Information, "Exclude Requirements",
                              "Please select a current evaluation standard to disable requirements.",
                              QMessageBox::Ok, dialog_parent);
        m_warning.exec();

        return;
    }

    set<string> selected_requirements;
    set<string> all_requirements = eval_man.currentRequirementNames();
    set<string> comments;

    // collect all requirements from all targets
    for (auto utn : utns)
    {
        traced_assert(dbcont_man.existsTarget(utn));

        auto& target = dbcont_man.target(utn);

        for (auto& req_name : target.evalExcludedRequirements())
        {
            if (!selected_requirements.count(req_name))
                selected_requirements.insert(req_name);
        }

        if (target.comment().size() && !comments.count(target.comment()))
            comments.insert(target.comment());
    }

    // add externally provided requirements
    if (exclude_requirements)
    {
        for (const auto& req_name : *exclude_requirements)
        {
            if (!selected_requirements.count(req_name))
                selected_requirements.insert(req_name);
        }
    }

    string comment = String::compress(comments, '\n');

    if (!eval_ui.editExcludedRequirements(String::compress(utns, ','),
                                          selected_requirements,
                                          all_requirements,
                                          comment, dialog_parent))
        return;

    // set reqs for all targets
    model.setTargetComment(utns, comment);
    model.setEvalExcludeRequirements(utns, selected_requirements);
}

void TargetListWidget::evalExcludeTimeWindowTarget(TargetModel& model,
                                                   DBContentManager& dbcont_man,
                                                   IEvalUIProvider& eval_ui,
                                                   QWidget* dialog_parent,
                                                   const Target& target)
{
    Utils::TimeWindowCollection twc;
    twc.add(Utils::TimeWindow(target.timeBegin(), target.timeEnd()));

    evalExcludeTimeWindowsTarget(model, dbcont_man, eval_ui, dialog_parent, { target.utn_ }, &twc);
}

void TargetListWidget::evalExcludeRequirementTarget(TargetModel& model,
                                                    DBContentManager& dbcont_man,
                                                    IEvalUIProvider& eval_ui,
                                                    QWidget* dialog_parent,
                                                    const Target& target,
                                                    const std::string& req_name)
{
    std::set<std::string> requirements;
    requirements.insert(req_name);

    evalExcludeRequirementsTarget(model, dbcont_man, eval_ui, dialog_parent, { target.utn_ }, &requirements);
}

void TargetListWidget::evalExcludeAllRequirementsTarget(TargetModel& model,
                                                        DBContentManager& dbcont_man,
                                                        IEvalUIProvider& eval_ui,
                                                        QWidget* dialog_parent,
                                                        const Target& target)
{
    auto all_requirements = dbcont_man.evalProvider().currentRequirementNames();

    evalExcludeRequirementsTarget(model, dbcont_man, eval_ui, dialog_parent, { target.utn_ }, &all_requirements);
}

void TargetListWidget::clearSelectedTargetsCommentsSlot()
{
    clearSelectedTargetsComments(selectedUTNs());
}

void TargetListWidget::evalUseSelectedTargetsSlot()
{
    evalUseSelectedTargets(model_, selectedUTNs());
}

void TargetListWidget::evalDisableSelectedTargetsSlot()
{
    evalDisableSelectedTargets(model_, selectedUTNs());
}

void TargetListWidget::evalClearTargetsExcludeTimeWindowsSlot()
{
    evalClearTargetsExcludeTimeWindows(model_, selectedUTNs());
}

void TargetListWidget::evalClearTargetsExcludeRequirementsSlot()
{
    evalClearTargetsExcludeRequirements(model_, selectedUTNs());
}

void TargetListWidget::evalExcludeTimeWindowsTargetSlot()
{
    evalExcludeTimeWindowsTarget(model_, dbcont_manager_, eval_ui_, this, selectedUTNs());
}

void TargetListWidget::evalExcludeRequirementsTargetSlot()
{
    evalExcludeRequirementsTarget(model_, dbcont_manager_, eval_ui_, this, selectedUTNs());
}

// void TargetListWidget::currentRowChanged(const QModelIndex& current, const QModelIndex& previous)
// {
//     if (!current.isValid())
//     {
//         loginf << "invalid index";
//         return;
//     }

//     auto const source_index = proxy_model_->mapToSource(current);
//     traced_assert(source_index.isValid());

//     const dbContent::Target& target = model_.getTargetOf(source_index);

//     loginf << "current target " << target.utn_;

//     dbcont_manager_.showUTN(target.utn_);

//     // Restore focus to table view
//     table_view_->setFocus();
// }

void TargetListWidget::selectionChanged(const QItemSelection& selected, const QItemSelection& deselected)
{
    // rows hidden by the filter drop out of the selection => the views keep showing what they show
    if (filter_changing_)
        return;

    std::set<unsigned int> selected_utns = selectedUTNs();

    loginf << "utns " << String::compress(selected_utns,',');

    // to restore focus after loading
    connect(&dbcont_manager_, &DBContentManager::viewLoadingDoneSignal,
            this, &TargetListWidget::loadingDoneSlot);

    dbcont_manager_.showUTNs(selected_utns);
}

/**
 * Notice: Changes no view => selectionChanged() ignores the selection changes caused by the filter.
 */
void TargetListWidget::filterChangedSlot(const QString& text)
{
    filter_changing_ = true;
    proxy_model_->setFilterWildcard(text);
    filter_changing_ = false;
}

/**
 * Closes and empties the filter field => all targets are listed again (e.g. on database close).
 */
void TargetListWidget::clearFilter()
{
    filter_field_->clear();
}

void TargetListWidget::loadingDoneSlot()
{
    disconnect(&dbcont_manager_, &DBContentManager::viewLoadingDoneSignal, this,
               &TargetListWidget::loadingDoneSlot);

    table_view_->setFocus();
}

void TargetListWidget::showMainColumns(bool show)
{
    model_.showMainColumns(show);

    for (int c : model_.mainColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

void TargetListWidget::showEvalColumns(bool show)
{
    model_.showEvalColumns(show);

    for (int c : model_.evalColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

void TargetListWidget::showDurationColumns(bool show)
{
    model_.showDurationColumns(show);

    for (int c : model_.durationColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

void TargetListWidget::showModeSColumns(bool show)
{
    model_.showModeSColumns(show);

    for (int c : model_.modeSColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

void TargetListWidget::showADSBColumns(bool show)
{
    model_.showADSBColumns(show);

    for (int c : model_.adsbColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

void TargetListWidget::showModeACColumns(bool show)
{
    model_.showModeACColumns(show);

    for (int c : model_.modeACColumns())
        table_view_->setColumnHidden(c, !show);

    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();
}

std::set<unsigned int> TargetListWidget::selectedUTNs() const
{
    traced_assert(table_view_);

    std::set<unsigned int> selected_indexes;

    QItemSelectionModel* selection_model = table_view_->selectionModel();

    QModelIndexList selected_indexes_list = selection_model->selectedIndexes();

    for (const QModelIndex& index : selected_indexes_list)
    {
        if (!index.isValid())
            continue;

        auto const source_index = proxy_model_->mapToSource(index);
        traced_assert(source_index.isValid());

        const dbContent::Target& target = model_.getTargetOf(source_index);

        selected_indexes.insert(target.utn_);
    }

    logdbg << "start " << String::compress(selected_indexes, ',');

    return selected_indexes;
}

}

