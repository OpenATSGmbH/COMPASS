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

#include "report/sectioncontenttable.h"

#include "json_fwd.hpp"

#include <QWidget>
#include <QTimer>
#include <QPointer>

#include <boost/optional.hpp>

#include <memory>
#include <string>

class PopupMenu;

class QPushButton;
class QTableView;
class QMenu;
class QToolBar;

namespace ResultReport
{

class IResultMenuProvider;

/**
 * Widget of a table content, created on demand by the content (createWidget()), the content keeps nothing of it.
 * - attaches to the item model and sort / filter proxy of the content, which hold the rows, sorting and filter
 * - builds the options and context menus, the menu provider of the result type adds the result's entries
 * - its own state (scroll positions, selected row) is written and restored by viewState() / setViewState()
 */
class SectionContentTableWidget : public QWidget
{
    Q_OBJECT // needed by findChildren() / qobject_cast, e.g. for the view state of a section's content widget

public:
    SectionContentTableWidget(SectionContentTable* content_table,
                              QWidget* parent = nullptr);
    virtual ~SectionContentTableWidget();

    QTableView* tableView();
    const QTableView* tableView() const;

    const SectionContentTable& contentTable() const { return *content_table_; }

    // result specific menu entries, set by the report view (not owned, nullptr = none)
    void setMenuProvider(IResultMenuProvider* menu_provider) { menu_provider_ = menu_provider; }

    void resizeContent();
    void updateColumnVisibility();

    int scrollPosV() const;
    int scrollPosH() const;

    // state of the widget (scroll positions, selected row), the table's own state is in its jsonConfig()
    nlohmann::json viewState() const;
    void setViewState(const nlohmann::json& j);

    static const int DoubleClickCheckIntervalMSecs;
    static const int MaxVisibleRows;

    static const std::string FieldConfigScrollPosV;
    static const std::string FieldConfigScrollPosH;
    static const std::string FieldConfigSelectedRow;

protected:
    bool eventFilter(QObject *watched, QEvent *event) override final;

private:
    void clicked(const QModelIndex& index);
    void doubleClicked(const QModelIndex& index);
    void customContextMenu(const QPoint& p);
    void performClickAction();
    void updateOptionsMenu();
    void addTableActions(QMenu& menu);
    void runFileCallback(const std::string& name);
    void copyContent();
    void copySelectedRow();
    void updateToolBar();
    void syncToolBar();
    void syncSortIndicator();
    void updateScrollBarV();
    void updateScrollBarH();
    int selectedRow() const;
    void applyPendingSelection();

    SectionContentTable*        content_table_     = nullptr;
    QTableView*                 table_view_        = nullptr;
    QPushButton*                options_button_    = nullptr;
    std::unique_ptr<PopupMenu>  options_menu_;
    QToolBar*                   col_group_toolbar_ = nullptr;
    IResultMenuProvider*        menu_provider_     = nullptr; // not owned

    // owned by the content, null if the content goes first
    QPointer<SectionContentTableModel>   model_;
    QPointer<TableQSortFilterProxyModel> proxy_model_;

    QTimer                        click_action_timer_;
    boost::optional<unsigned int> last_clicked_row_index_;
    boost::optional<int>          scroll_pos_h_;
    boost::optional<int>          scroll_pos_v_;
    boost::optional<int>          pending_selected_row_;       // source row to select once its row exists (restore, model reset)
    bool                          restoring_selection_ = false; // selection set by code => no click action
};

}
