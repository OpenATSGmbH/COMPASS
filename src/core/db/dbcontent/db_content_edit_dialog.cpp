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

#include "dbcontent/db_content_edit_dialog.h"
#include "appstate.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/variable/metavariable.h"
#include "dbcontent/variable/metavariabledetailwidget.h"
#include "dbcontent/variable/variable.h"
#include "dbcontent/variable/variabledetailwidget.h"
#include "logger.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSplitter>
#include <QStackedWidget>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

#include <algorithm>

using namespace std;

namespace dbContent
{

namespace
{
    constexpr int kKindRole = Qt::UserRole + 1;
    constexpr int kNameRole = Qt::UserRole + 2;
    constexpr int kDBContentRole = Qt::UserRole + 3;

    enum ItemKind
    {
        Kind_Group = 1,    // top-level "Meta" / "CAT001" / ... container
        Kind_MetaVar = 2,
        Kind_DBContentVar = 3,
    };

    constexpr const char* kMetaGroupName = "Meta";
}

DBContentEditDialog::DBContentEditDialog(DBContentManager& dbcont_man, QWidget* parent)
    : QDialog(parent), dbcont_man_(dbcont_man)
{
    if (dbcont_man_.appState().expertMode())
        setWindowTitle("DBContent");
    else
        setWindowTitle("Show DBContent");

    setWindowFlags(Qt::Window | Qt::WindowTitleHint | Qt::CustomizeWindowHint);

    setModal(true);
    setMinimumSize(QSize(900, 600));
    setObjectName("dbcontent_edit_dialog");

    QSettings settings("COMPASS", "DBContentEditDialog");

    auto* main_layout = new QVBoxLayout();

    splitter_ = new QSplitter(Qt::Horizontal);

    // tree
    tree_widget_ = new QTreeWidget();
    tree_widget_->setObjectName("variable_tree");
    tree_widget_->setHeaderHidden(true);
    tree_widget_->setColumnCount(1);
    tree_widget_->setUniformRowHeights(true);
    connect(tree_widget_, &QTreeWidget::currentItemChanged,
            this, &DBContentEditDialog::itemSelectedSlot);
    connect(tree_widget_, &QTreeWidget::itemExpanded,
            this, &DBContentEditDialog::itemExpandedSlot);
    splitter_->addWidget(tree_widget_);

    // detail stack on the right
    auto* scroll = new QScrollArea();
    scroll->setWidgetResizable(true);

    detail_stack_ = new QStackedWidget();
    detail_stack_->setObjectName("detail_stack");

    placeholder_ = new QLabel("Select a Meta or DBContent variable from the tree.");
    static_cast<QLabel*>(placeholder_)->setAlignment(Qt::AlignCenter);
    detail_stack_->addWidget(placeholder_);

    meta_detail_widget_ = new MetaVariableDetailWidget(dbcont_man_);
    connect(meta_detail_widget_, &MetaVariableDetailWidget::metaVariableRenamedSignal,
            this, &DBContentEditDialog::metaVariableRenamedSlot);
    connect(meta_detail_widget_, &MetaVariableDetailWidget::metaVariableDeletedSignal,
            this, &DBContentEditDialog::metaVariableDeletedSlot);
    detail_stack_->addWidget(meta_detail_widget_);

    var_detail_widget_ = new VariableDetailWidget(dbcont_man_);
    detail_stack_->addWidget(var_detail_widget_);

    // the rename is done by DBContent, which notifies through the manager
    connect(&dbcont_man_, &DBContentManager::variableRenamedSignal,
            this, &DBContentEditDialog::variableRenamedSlot);

    scroll->setWidget(detail_stack_);
    splitter_->addWidget(scroll);

    splitter_->setStretchFactor(0, 0);
    splitter_->setStretchFactor(1, 1);
    splitter_->restoreState(settings.value("mainSplitterSizes").toByteArray());
    if (splitter_->sizes().value(0, 0) <= 0)
        splitter_->setSizes({320, 580});

    main_layout->addWidget(splitter_, 1);

    // close button
    auto* button_layout = new QHBoxLayout();
    button_layout->addStretch();

    auto* ok_button = new QPushButton("Close");
    ok_button->setObjectName("close_button");
    ok_button->setIcon(QIcon());
    ok_button->setToolTip("Close the dialog");
    connect(ok_button, &QPushButton::clicked, this, &DBContentEditDialog::accept);
    button_layout->addWidget(ok_button);

    main_layout->addLayout(button_layout);

    setLayout(main_layout);

    rebuildTree();
    showPlaceholder();
}

DBContentEditDialog::~DBContentEditDialog()
{
    QSettings settings("COMPASS", "DBContentEditDialog");
    settings.setValue("mainSplitterSizes", splitter_->saveState());
}

void DBContentEditDialog::rebuildTree()
{
    traced_assert(tree_widget_);

    tree_widget_->blockSignals(true);
    tree_widget_->clear();

    // Meta group
    {
        auto* meta_item = new QTreeWidgetItem(tree_widget_);
        meta_item->setText(0, kMetaGroupName);
        meta_item->setData(0, kKindRole, Kind_Group);
        meta_item->setData(0, kNameRole, kMetaGroupName);

        std::vector<std::string> meta_names;
        meta_names.reserve(dbcont_man_.metaVariables().size());
        for (const auto& mv_it : dbcont_man_.metaVariables())
            meta_names.push_back(mv_it.first);
        std::sort(meta_names.begin(), meta_names.end());

        for (const auto& name : meta_names)
        {
            auto* leaf = new QTreeWidgetItem(meta_item);
            leaf->setText(0, name.c_str());
            leaf->setData(0, kKindRole, Kind_MetaVar);
            leaf->setData(0, kNameRole, name.c_str());
            leaf->setToolTip(0, dbcont_man_.metaVariable(name).info(true).c_str());
        }
    }

    // One top-level item per DBContent, alphabetically by DBContent name.
    std::vector<std::string> dbc_names;
    dbc_names.reserve(static_cast<size_t>(std::distance(dbcont_man_.begin(), dbcont_man_.end())));
    for (auto it = dbcont_man_.begin(); it != dbcont_man_.end(); ++it)
        dbc_names.push_back(it->first);
    std::sort(dbc_names.begin(), dbc_names.end());

    for (const auto& dbc_name : dbc_names)
    {
        auto* dbc_item = new QTreeWidgetItem(tree_widget_);
        dbc_item->setText(0, dbc_name.c_str());
        dbc_item->setData(0, kKindRole, Kind_Group);
        dbc_item->setData(0, kNameRole, dbc_name.c_str());

        DBContent& dbc = dbcont_man_.dbContent(dbc_name);

        std::vector<std::string> var_names;
        for (const auto& v_it : dbc.variables())
            var_names.push_back(v_it.first);
        std::sort(var_names.begin(), var_names.end());

        for (const auto& var_name : var_names)
        {
            auto* leaf = new QTreeWidgetItem(dbc_item);
            leaf->setText(0, var_name.c_str());
            leaf->setData(0, kKindRole, Kind_DBContentVar);
            leaf->setData(0, kNameRole, var_name.c_str());
            leaf->setData(0, kDBContentRole, dbc_name.c_str());
            leaf->setToolTip(0, dbc.variable(var_name).info(true).c_str());
        }
    }

    tree_widget_->collapseAll();
    tree_widget_->blockSignals(false);
}

void DBContentEditDialog::itemExpandedSlot(QTreeWidgetItem* item)
{
    if (!item)
        return;

    // Only top-level groups participate in the one-expanded-at-a-time rule.
    if (item->parent() != nullptr)
        return;

    tree_widget_->blockSignals(true);
    for (int i = 0; i < tree_widget_->topLevelItemCount(); ++i)
    {
        QTreeWidgetItem* sibling = tree_widget_->topLevelItem(i);
        if (sibling != item && sibling->isExpanded())
            tree_widget_->collapseItem(sibling);
    }
    tree_widget_->blockSignals(false);
}

void DBContentEditDialog::itemSelectedSlot(QTreeWidgetItem* current, QTreeWidgetItem* /*previous*/)
{
    if (!current)
    {
        showPlaceholder();
        return;
    }

    int kind = current->data(0, kKindRole).toInt();

    if (kind == Kind_MetaVar)
    {
        std::string name = current->data(0, kNameRole).toString().toStdString();
        if (!dbcont_man_.existsMetaVariable(name))
        {
            showPlaceholder();
            return;
        }
        meta_detail_widget_->show(dbcont_man_.metaVariable(name));
        detail_stack_->setCurrentWidget(meta_detail_widget_);
    }
    else if (kind == Kind_DBContentVar)
    {
        std::string dbc_name = current->data(0, kDBContentRole).toString().toStdString();
        std::string var_name = current->data(0, kNameRole).toString().toStdString();

        if (!dbcont_man_.existsDBContent(dbc_name))
        {
            showPlaceholder();
            return;
        }

        DBContent& dbc = dbcont_man_.dbContent(dbc_name);
        if (!dbc.hasVariable(var_name))
        {
            showPlaceholder();
            return;
        }

        var_detail_widget_->show(dbc.variable(var_name));
        detail_stack_->setCurrentWidget(var_detail_widget_);
    }
    else
    {
        showPlaceholder();
    }
}

void DBContentEditDialog::showPlaceholder()
{
    if (meta_detail_widget_)
        meta_detail_widget_->clear();
    if (var_detail_widget_)
        var_detail_widget_->clear();
    detail_stack_->setCurrentWidget(placeholder_);
}

/**
 * Returns the leaf with the given name below the given top-level group, nullptr if not found.
 */
QTreeWidgetItem* DBContentEditDialog::findLeaf(const std::string& group_name, const std::string& name) const
{
    const QString group_qname = QString::fromStdString(group_name);
    const QString qname       = QString::fromStdString(name);

    for (int i = 0; i < tree_widget_->topLevelItemCount(); ++i)
    {
        QTreeWidgetItem* group = tree_widget_->topLevelItem(i);

        if (group->data(0, kNameRole).toString() != group_qname)
            continue;

        for (int j = 0; j < group->childCount(); ++j)
        {
            if (group->child(j)->data(0, kNameRole).toString() == qname)
                return group->child(j);
        }

        return nullptr;
    }

    return nullptr;
}

/**
 * Notice: Updated in place, a rebuild might happen during the click on another leaf.
 */
void DBContentEditDialog::renameLeaf(QTreeWidgetItem* leaf,
                                     const std::string& new_name,
                                     const std::string& tooltip)
{
    traced_assert(leaf);

    QSignalBlocker block(tree_widget_);

    leaf->setText(0, new_name.c_str());
    leaf->setData(0, kNameRole, new_name.c_str());
    leaf->setToolTip(0, tooltip.c_str());
}

/**
 * Meta variable renamed in the detail widget.
 */
void DBContentEditDialog::metaVariableRenamedSlot(const std::string& old_name, const std::string& new_name)
{
    auto* leaf = findLeaf(kMetaGroupName, old_name);

    if (leaf)
        renameLeaf(leaf, new_name, dbcont_man_.metaVariable(new_name).info(true));
}

/**
 * Meta variable deleted in the detail widget, which cleared itself.
 */
void DBContentEditDialog::metaVariableDeletedSlot()
{
    rebuildTree();
    showPlaceholder();
}

/**
 */
void DBContentEditDialog::variableRenamedSlot(const std::string& dbcont_name,
                                              const std::string& old_name,
                                              const std::string& new_name)
{
    auto* leaf = findLeaf(dbcont_name, old_name);

    if (leaf)
        renameLeaf(leaf, new_name, dbcont_man_.dbContent(dbcont_name).variable(new_name).info(true));

    // meta variable tooltips list the variable names
    auto* meta_group = tree_widget_->topLevelItemCount() ? tree_widget_->topLevelItem(0) : nullptr;

    if (!meta_group || meta_group->data(0, kNameRole).toString() != kMetaGroupName)
        return;

    for (int i = 0; i < meta_group->childCount(); ++i)
    {
        QTreeWidgetItem*  meta_leaf = meta_group->child(i);
        const std::string meta_name = meta_leaf->data(0, kNameRole).toString().toStdString();

        if (dbcont_man_.existsMetaVariable(meta_name))
            meta_leaf->setToolTip(0, dbcont_man_.metaVariable(meta_name).info(true).c_str());
    }
}

}
