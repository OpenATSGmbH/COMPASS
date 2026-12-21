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

#include "filtermanagerwidget.h"

#include "dbfilter.h"
#include "dbfilterwidget.h"
#include "filtergeneratordialog.h"
#include "filtermanager.h"
#include "global.h"
#include "logger.h"
#include "files.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QPushButton>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <QCheckBox>
#include <QScrollArea>

using namespace Utils;

/**
 */
FilterManagerWidget::FilterManagerWidget(FilterManager& filter_manager, 
                                         QWidget* parent,
                                         Qt::WindowFlags f)
:   ToolBoxWidget(parent)
,   filter_manager_         (filter_manager)
{
    setObjectName("filter_manager_widget");

    QFont font_bold;
    font_bold.setBold(true);

    QVBoxLayout* layout = new QVBoxLayout();

    // top
    QHBoxLayout* top_layout = new QHBoxLayout();

    // use filters stuff
    filters_check_ = new QCheckBox();
    filters_check_->setObjectName("filter_use_check");
    filters_check_->setChecked(filter_manager_.useFilters());
    connect(filters_check_, &QCheckBox::clicked, this, &FilterManagerWidget::toggleUseFilters);

    top_layout->addWidget(filters_check_);
    top_layout->addStretch();

    layout->addLayout(top_layout);

    scroll_area_ = new QScrollArea;
    scroll_area_->setHorizontalScrollBarPolicy(Qt::ScrollBarPolicy::ScrollBarAsNeeded);
    scroll_area_->setWidgetResizable(true);

    QWidget* scroll_widget = new QWidget;

    QVBoxLayout* scroll_layout = new QVBoxLayout;
    scroll_layout->setContentsMargins(0, 0, 0, 0);
    scroll_layout->setSpacing(0);

    ds_filter_layout_ = new QVBoxLayout;
    ds_filter_layout_->setContentsMargins(0, 0, 0, 0);
    ds_filter_layout_->setSpacing(0);

    scroll_layout->addLayout(ds_filter_layout_);
    scroll_layout->addStretch(1);

    scroll_widget->setLayout(scroll_layout);

    scroll_area_->setWidget(scroll_widget);

    layout->addWidget(scroll_area_);

    setLayout(layout);

    updateFilters();

    setDisabled(true);

    connect(&filter_manager_, &FilterManager::changedFiltersSignal, this, &FilterManagerWidget::updateFilters);
    connect(&filter_manager_, &FilterManager::useFiltersChangedSignal, this, &FilterManagerWidget::updateUseFilters);
    connect(&filter_manager_, &FilterManager::databaseOpenedSignal, this, &FilterManagerWidget::databaseOpened);
    connect(&filter_manager_, &FilterManager::databaseClosedSignal, this, [ this ] () { setDisabled(true); });
}

/**
 */
FilterManagerWidget::~FilterManagerWidget()
{
}

/**
 */
QIcon FilterManagerWidget::toolIcon() const 
{
    return Utils::Files::IconProvider::getIcon(filters_check_->isChecked() ?
                                                   "db_filters_enabled.png" : "db_filters.png");
}

/**
 */
std::string FilterManagerWidget::toolName() const 
{
    return "Filters";
}

/**
 */
std::string FilterManagerWidget::toolInfo() const 
{
    return "Filters";
}

/**
 */
std::vector<std::string> FilterManagerWidget::toolLabels() const 
{
    return { "Filters" };
}

/**
 */
int FilterManagerWidget::defaultWidthPercent() const
{
    return 30;
}

/**
 */
void FilterManagerWidget::addToConfigMenu(QMenu* menu) 
{
    QAction* new_filter_action = menu->addAction("Add New Filter");
    connect(new_filter_action, &QAction::triggered, this, &FilterManagerWidget::addFilter);

    auto edit_menu = menu->addMenu("Edit Filter");
    auto delete_menu = menu->addMenu("Delete Filter");
    bool has_custom = false;

    for (const auto& filter : filter_manager_.filters())
    {
        if (filter->isCustom())
        {
            has_custom = true;
            std::string name = filter->getName();

            QAction* edit_action = edit_menu->addAction(QString::fromStdString(name));
            connect(edit_action, &QAction::triggered, this, [this, name]() { editFilter(name); });

            QAction* delete_action = delete_menu->addAction(QString::fromStdString(name));
            connect(delete_action, &QAction::triggered, this, [this, name]() { deleteFilter(name); });
        }
    }
    edit_menu->setEnabled(has_custom);
    delete_menu->setEnabled(has_custom);

    menu->addSeparator();

    auto expand_all_action = menu->addAction("Expand All");
    connect(expand_all_action, &QAction::triggered, this, &FilterManagerWidget::expandAll);

    auto collapse_all_action = menu->addAction("Collapse All");
    connect(collapse_all_action, &QAction::triggered, this, &FilterManagerWidget::collapseAll);

    auto collapse_unused_action = menu->addAction("Collapse Unused");
    connect(collapse_unused_action, &QAction::triggered, this, &FilterManagerWidget::collapseUnused);
}

/**
 */
void FilterManagerWidget::addToToolBar(QToolBar* tool_bar)
{
}

/**
 */
void FilterManagerWidget::rightClicked()
{
    bool enabled = filters_check_->isChecked();
    filters_check_->setChecked(!enabled);

    toggleUseFilters();
}

/**
 */
void FilterManagerWidget::loadingStarted()
{
    // The offline load progress dialog (Qt::ApplicationModal) blocks input
    // application-wide. In LiveRunning the started→done envelope wraps the
    // entire live session, so disabling here would freeze the filter panel
    // for the duration of live mode. Either way: nothing to disable.
}

/**
 */
void FilterManagerWidget::loadingDone()
{
}

/**
 */
QCheckBox *FilterManagerWidget::filtersCheckBox() const
{
    traced_assert(filters_check_);
    return filters_check_;
}

/**
 */
void FilterManagerWidget::toggleUseFilters()
{
    traced_assert(filters_check_);

    bool checked = filters_check_->checkState() == Qt::Checked;
    logdbg << "setting use limit to " << checked;
    filter_manager_.useFilters(checked);

    emit iconChangedSignal();
}

/**
 */
void FilterManagerWidget::updateUseFilters ()
{
    traced_assert(filters_check_);
    filters_check_->setChecked(filter_manager_.useFilters());

    emit iconChangedSignal();
}

/**
 */
void FilterManagerWidget::deleteFilter(const std::string& name)
{
    // the widget goes first, it refers to the filter
    DBFilter* filter = filter_manager_.getFilter(name);
    traced_assert(filter);

    auto it = filter_widgets_.find(filter);
    if (it != filter_widgets_.end())
    {
        delete it->second;
        filter_widgets_.erase(it);
    }

    filter_manager_.deleteFilter(name);
    updateFilters();
}

/**
 */
void FilterManagerWidget::editFilter(const std::string& name)
{
    loginf << "filter '" << name << "'";

    traced_assert(filter_manager_.hasFilter(name));
    DBFilter* filter = filter_manager_.getFilter(name);
    traced_assert(filter);
    traced_assert(filter->isCustom());

    FilterGeneratorDialog dialog(filter_manager_, *filter, this);
    if (dialog.exec() == QDialog::Accepted)
    {
        updateFilters();
    }
}

void FilterManagerWidget::addFilter()
{
    loginf;

    FilterGeneratorDialog filter_generator(filter_manager_, this);
    if (filter_generator.exec() == QDialog::Accepted)
    {
        filter_manager_.sortFilters();
        updateFilters();
    }
}

/**
 */
void FilterManagerWidget::updateFilters()
{
    loginf;

    while (!ds_filter_layout_->isEmpty())
    {
        auto item = ds_filter_layout_->takeAt(0);

        // deletes only the layout item, not the contained widget
        delete item;
    }

    auto& filters = filter_manager_.filters();

    for (auto& it : filters)
    {
        logdbg << "filter " << it->getName();

        if (!it->getActive())
            filterWidget(*it)->collapse();

        //connect(it->widget(), &DBFilterWidget::filterContentChanged, this, &FilterManagerWidget::syncFilterLayouts, Qt::UniqueConnection);

        ds_filter_layout_->addWidget(filterWidget(*it));
    }

    syncFilterLayouts();

    loginf << "done";
}

/**
 */
void FilterManagerWidget::databaseOpened() 
{ 
    setDisabled(false); 
}

/**
 */
void FilterManagerWidget::expandAll()
{
    auto& filters = filter_manager_.filters();

    for (auto& it : filters)
        filterWidget(*it)->expand();
}

/**
 */
void FilterManagerWidget::collapseAll()
{
    auto& filters = filter_manager_.filters();

    for (auto& it : filters)
        filterWidget(*it)->collapse();
}

/**
 */
void FilterManagerWidget::collapseUnused()
{
    auto& filters = filter_manager_.filters();

    for (auto& it : filters)
    {
        if (it->getActive())
            filterWidget(*it)->expand();
        else
            filterWidget(*it)->collapse();
    }
}

/**
 */
void FilterManagerWidget::syncFilterLayouts()
{
    auto& filters = filter_manager_.filters();

    const int MaxWidth = 300;

    std::map<DBFilter*, bool> has_acceptable_width;

    int max_width = 0;
    for (auto& it : filters)
    {
        int  col_width = filterWidget(*it)->columnWidth(0);
        bool width_ok  = col_width > 0 && col_width <= MaxWidth;

        has_acceptable_width[ it.get() ] = width_ok;

        if (width_ok && col_width > max_width)
            max_width = col_width;
    }

    if (max_width <= 0)
        max_width = MaxWidth;

    for (auto& it : filters)
    {
        bool width_ok = has_acceptable_width.at(it.get());

        //if label had a valid width, set it to the synced width
        if (width_ok)
            filterWidget(*it)->setFixedColumnWidth(0, max_width);

        //no label can be bigger than max width
        filterWidget(*it)->setMaximumColumnWidth(0, MaxWidth);
    }
}

/**
 * Returns the widget of the filter, created by the filter on first use and owned here.
 */
DBFilterWidget* FilterManagerWidget::filterWidget(DBFilter& filter)
{
    auto it = filter_widgets_.find(&filter);
    if (it != filter_widgets_.end())
        return it->second;

    DBFilterWidget* widget = filter.createWidget();
    traced_assert(widget);

    filter_widgets_[ &filter ] = widget;

    return widget;
}

