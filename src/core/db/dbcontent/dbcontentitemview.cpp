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

#include "dbcontentitemview.h"
#include "dbcontentitemmodel.h"
#include "dbcontentitemprovider.h"

#include "filterfield.h"
#include "waitspinner.h"
#include "files.h"
#include "traced_assert.h"
#include "logger.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSortFilterProxyModel>
#include <QStandardItemModel>
#include <QToolButton>
#include <QTreeView>
#include <QVBoxLayout>
#include <QApplication>

/**
 */
DBContentItemView::DBContentItemView(DBContentItemModel& model, QWidget* parent)
    : QWidget(parent)
    , model_(model)
{
    QVBoxLayout* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(2);

    // between model and view: passes the in-place row updates on => selection and scroll position stay
    proxy_model_ = new QSortFilterProxyModel(this);
    proxy_model_->setSourceModel(&model_);
    proxy_model_->setFilterCaseSensitivity(Qt::CaseInsensitive);
    proxy_model_->setFilterKeyColumn(-1); // all columns, e.g. the identification of the UTN mode

    // Item tree view (added to the layout below the filter field)
    tree_view_ = new QTreeView(this);
    tree_view_->setObjectName("item_tree");
    tree_view_->setModel(proxy_model_);
    tree_view_->setRootIsDecorated(false);
    //flat list of same-height rows: skips the per-row size hint computation
    //(which queries the model for each item) on every model reset
    tree_view_->setUniformRowHeights(true);
    tree_view_->setContextMenuPolicy(Qt::CustomContextMenu);

    connect(tree_view_, &QTreeView::customContextMenuRequested, this, &DBContentItemView::contextMenuSlot);

    connect(tree_view_, &QTreeView::doubleClicked, this, [ this ] (const QModelIndex& index)
    {
        model_.itemDoubleClickedSlot(proxy_model_->mapToSource(index));
    });

    // Grouping combo - populated before connecting to avoid spurious setGrouping() calls
    QHBoxLayout* grouping_layout = new QHBoxLayout();

    QLabel* grouping_label = new QLabel("Item Mode", this);
    grouping_label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    grouping_layout->addWidget(grouping_label);

    grouping_box_ = new QComboBox(this);

    for (auto g : DBContentItemProvider::getGroupings())
    {
        grouping_box_->addItem(
            QString::fromStdString(DBContentItemProvider::groupingToString(g)));
    }

    grouping_box_->setCurrentText(
        QString::fromStdString(
            DBContentItemProvider::groupingToString(model_.provider().grouping())));

    connect(grouping_box_, &QComboBox::currentTextChanged,
            this, &DBContentItemView::groupingChangedSlot);

    grouping_layout->addWidget(grouping_box_);

    // filter: lists only the items whose name (or identification) matches, button opens / closes the field
    filter_field_ = new FilterField(tree_view_, "items", this);
    filter_field_->watch(grouping_box_);

    connect(filter_field_, &FilterField::filterChangedSignal, this, &DBContentItemView::filterChangedSlot);

    grouping_layout->addWidget(filter_field_->button());

    // wait icon while the list shows the items of the previous data (reload)
    stale_spinner_ = new WaitSpinnerWidget(this);
    grouping_layout->addWidget(stale_spinner_);

    connect(&model_, &DBContentItemModel::staleChangedSignal, this, &DBContentItemView::updateStaleIndication);
    updateStaleIndication();

    layout->addLayout(grouping_layout);
    layout->addWidget(filter_field_->edit());

    connect(&model_.provider(), &DBContentItemProvider::groupingChangedSignal,
            this, &DBContentItemView::updateGrouping);

    layout->addWidget(tree_view_);
}

/**
 */
void DBContentItemView::groupingChangedSlot(const QString& text)
{
    QApplication::setOverrideCursor(Qt::WaitCursor);

    model_.provider().setGrouping(
        DBContentItemProvider::groupingFromString(text.toStdString()), true);

    QApplication::restoreOverrideCursor();
}

/**
 * Case-insensitive, matches anywhere in the name, * and ? as wildcards; empty lists all items.
 */
void DBContentItemView::filterChangedSlot(const QString& text)
{
    proxy_model_->setFilterWildcard(text);
}

/**
 * Closes and empties the filter field => all items are listed again (e.g. on database close).
 */
void DBContentItemView::clearFilter()
{
    filter_field_->clear();
}

/**
 * Notice: "All" and "Others" act on all items, also the ones the filter does not list.
 */
void DBContentItemView::contextMenuSlot(const QPoint& pos)
{
    const QModelIndex index = proxy_model_->mapToSource(tree_view_->indexAt(pos));

    model_.showContextMenu(index, tree_view_->viewport()->mapToGlobal(pos), tree_view_);
}

/**
 */
void DBContentItemView::updateGrouping()
{
    auto new_text = QString::fromStdString(model_.provider().groupingAsString());

    traced_assert(isGroupingActive(model_.provider().grouping()));
    traced_assert(grouping_box_->findText(new_text) >= 0);

    if (grouping_box_->currentText() == new_text)
        return;

    grouping_box_->blockSignals(true);
    grouping_box_->setCurrentText(new_text);
    grouping_box_->blockSignals(false);
}

/**
 */
void DBContentItemView::updateStaleIndication()
{
    const bool stale = model_.isStale();

    stale_spinner_->setSpinning(stale);
    stale_spinner_->setToolTip(stale ? "Data is being reloaded" : QString());
}

/**
 */
dbContent::Grouping DBContentItemView::currentGrouping() const
{
    return model_.provider().grouping();
}

/**
 */
void DBContentItemView::setActiveGroupings(unsigned int flags)
{
    active_groupings_ = flags;

    auto* model = qobject_cast<QStandardItemModel*>(grouping_box_->model());
    traced_assert(model);

    const auto all_groupings = DBContentItemProvider::getGroupings();
    traced_assert(static_cast<int>(all_groupings.size()) == model->rowCount());

    for (int i = 0; i < model->rowCount(); ++i)
    {
        const unsigned int g_flag = 1u << static_cast<unsigned int>(all_groupings[i]);
        if (auto* item = model->item(i))
            item->setEnabled((flags & g_flag) != 0);
    }

    //!default grouping shall always be active!
    traced_assert(isGroupingActive(DBContentItemProvider::DefaultGrouping));
}

/**
 */
bool DBContentItemView::isGroupingActive(dbContent::Grouping grouping) const
{
    const unsigned int g_flag = 1u << static_cast<unsigned int>(grouping);
    return (active_groupings_ & g_flag) != 0;
}
