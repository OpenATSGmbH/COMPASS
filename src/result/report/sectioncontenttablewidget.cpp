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

#include "report/sectioncontenttablewidget.h"
#include "report/sectioncontenttable.h"
#include "report/iresultmenuprovider.h"

#include "popupmenu.h"

#include "logger.h"
#include "ui_test_common.h"
#include "files.h"
#include "traced_assert.h"

#include "json.hpp"

#include <QApplication>
#include <QClipboard>
#include <QEvent>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollBar>
#include <QShortcut>
#include <QStyledItemDelegate>
#include <QTableView>
#include <QToolBar>
#include <QVBoxLayout>

namespace ResultReport
{

const int SectionContentTableWidget::DoubleClickCheckIntervalMSecs = 300;
const int SectionContentTableWidget::MaxVisibleRows                = 20;

const std::string SectionContentTableWidget::FieldConfigScrollPosV  = "scroll_pos_v";
const std::string SectionContentTableWidget::FieldConfigScrollPosH  = "scroll_pos_h";
const std::string SectionContentTableWidget::FieldConfigSelectedRow = "selected_row";

namespace
{
    /**
     * Shows the icon of a cell: the table provides the icon file name (CellIconRole), the icon is a UI resource.
     */
    class CellIconDelegate : public QStyledItemDelegate
    {
    public:
        explicit CellIconDelegate(QObject* parent = nullptr)
        :   QStyledItemDelegate(parent)
        {
        }

    protected:
        void initStyleOption(QStyleOptionViewItem* option, const QModelIndex& index) const override
        {
            QStyledItemDelegate::initStyleOption(option, index);

            const QVariant icon_fn = index.data(SectionContentTable::CellIconRole);
            if (!icon_fn.isValid())
                return;

            option->icon      = Utils::Files::IconProvider::getIcon(icon_fn.toString().toStdString());
            option->features |= QStyleOptionViewItem::HasDecoration;

            //icon size as QStyledItemDelegate determines it for a decoration role icon
            const QIcon::Mode  mode  = !(option->state & QStyle::State_Enabled) ? QIcon::Disabled :
                                       (option->state & QStyle::State_Selected) ? QIcon::Selected : QIcon::Normal;
            const QIcon::State state = (option->state & QStyle::State_Open) ? QIcon::On : QIcon::Off;

            option->decorationSize = option->icon.actualSize(option->decorationSize, mode, state);
        }
    };
}

/**
 */
SectionContentTableWidget::SectionContentTableWidget(SectionContentTable* content_table,
                                                     QWidget* parent)
:   QWidget       (parent       )
,   content_table_(content_table)
{
    traced_assert(content_table_);

    UI_TEST_OBJ_NAME(this, QString::fromStdString("Table " + content_table_->name() + " Content"));

    QVBoxLayout* main_layout = new QVBoxLayout();
    setLayout(main_layout);

    QHBoxLayout* upper_layout  = new QHBoxLayout();

    QLabel* table_label = new QLabel(("Table: " + content_table_->name()).c_str());
    UI_TEST_OBJ_NAME(table_label, QString::fromStdString("Table " + content_table_->name() + " Label"));
    upper_layout->addWidget(table_label);
    upper_layout->addStretch();
    
    const auto& col_groups = content_table->columnGroups();

    if (!col_groups.empty())
    {
        col_group_toolbar_ = new QToolBar;
        col_group_toolbar_->setIconSize(UI_ICON_SIZE);

        upper_layout->addWidget(col_group_toolbar_);
    }

    upper_layout->addStretch();

    options_button_ = new QPushButton;
    UI_TEST_OBJ_NAME(options_button_, QString::fromStdString("Table " + content_table_->name() + " Options Button"));
    options_button_->setStyleSheet("QPushButton::menu-indicator { image: none; }");
    options_button_->setIcon(Utils::Files::IconProvider::getIcon("edit.png"));
    options_button_->setFixedSize(UI_ICON_SIZE); 
    options_button_->setFlat(UI_ICON_BUTTON_FLAT);

    options_menu_.reset(new PopupMenu(options_button_));
    options_menu_->setPreShowCallback([ = ] () { this->updateOptionsMenu(); });

    upper_layout->addWidget(options_button_);

    main_layout->addLayout(upper_layout);

    table_view_ = new QTableView;
    UI_TEST_OBJ_NAME(table_view_, QString::fromStdString("Table " + content_table->name()));

    //models of the table, which holds the sorting and filter state
    model_       = content_table->itemModel();
    proxy_model_ = content_table->proxyModel();

    table_view_->setModel(proxy_model_);

    //the header shows the table's sorting, a header click sorts the table's proxy
    if (content_table->sortable())
    {
        table_view_->horizontalHeader()->setSortIndicator(proxy_model_->sortColumn(), proxy_model_->sortOrder());
        table_view_->setSortingEnabled(true);
    }

    table_view_->setItemDelegate(new CellIconDelegate(table_view_));

    table_view_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_view_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_view_->horizontalHeader()->resizeSections(QHeaderView::ResizeToContents);
    table_view_->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    table_view_->setContextMenuPolicy(Qt::CustomContextMenu);
    table_view_->setWordWrap(true);
    table_view_->setFocusPolicy(Qt::StrongFocus);

    table_view_->reset();

    connect(table_view_, &QTableView::customContextMenuRequested,
            this, &SectionContentTableWidget::customContextMenu);
    connect(table_view_->selectionModel(), &QItemSelectionModel::currentRowChanged,
            this, &SectionContentTableWidget::clicked);
    connect(table_view_, &QTableView::pressed,
            this, &SectionContentTableWidget::clicked);
    connect(table_view_, &QTableView::doubleClicked,
            this, &SectionContentTableWidget::doubleClicked);

    connect(table_view_->verticalScrollBar(), &QScrollBar::rangeChanged,
            this, &SectionContentTableWidget::updateScrollBarV);
    connect(table_view_->horizontalScrollBar(), &QScrollBar::rangeChanged,
            this, &SectionContentTableWidget::updateScrollBarH);

    //a reset clears the selection (on-demand rows loaded, show unused toggled)
    connect(proxy_model_, &QAbstractItemModel::modelReset,
            this, &SectionContentTableWidget::applyPendingSelection);

    //show unused toggled => selected again after the reset, if still shown
    auto keepSelection = [ this ] ()
    {
        int selected_row = selectedRow();
        if (selected_row >= 0)
            pending_selected_row_ = selected_row;
    };

    //changes reported by the table
    connect(model_, &SectionContentTableModel::showUnusedAboutToChangeSignal, this, keepSelection);
    connect(model_, &SectionContentTableModel::columnVisibilityChangedSignal,
            this, &SectionContentTableWidget::updateColumnVisibility);
    connect(model_, &SectionContentTableModel::columnVisibilityChangedSignal,
            this, &SectionContentTableWidget::syncToolBar);

    //sorted by the table (restored config) => the header shows it
    connect(proxy_model_, &QAbstractItemModel::layoutChanged,
            this, &SectionContentTableWidget::syncSortIndicator);
    connect(model_, &SectionContentTableModel::contentLoadedSignal,
            this, &SectionContentTableWidget::resizeContent);

    auto copy_row_shortcut = new QShortcut(QKeySequence::Copy, table_view_);
    copy_row_shortcut->setContext(Qt::WidgetShortcut);
    connect(copy_row_shortcut, &QShortcut::activated, this, &SectionContentTableWidget::copySelectedRow);
    
    //    if (num_columns_ > 5)
    //        table_view_->horizontalHeader()->setMaximumSectionSize(150);
    
    resizeContent();

    table_view_->verticalScrollBar()->installEventFilter(this);
    table_view_->horizontalScrollBar()->installEventFilter(this);

    main_layout->addWidget(table_view_);

    click_action_timer_.setSingleShot(true);
    click_action_timer_.setInterval(DoubleClickCheckIntervalMSecs);

    QObject::connect(&click_action_timer_, &QTimer::timeout, this, &SectionContentTableWidget::performClickAction);

    updateToolBar();
}

/**
 */
SectionContentTableWidget::~SectionContentTableWidget()
{
}

/**
 */
void SectionContentTableWidget::resizeContent()
{
    table_view_->resizeColumnsToContents();
    table_view_->resizeRowsToContents();

    // Size the table to its content height (header + rows) so it neither gets
    // compressed to a few pixels in a busy section nor balloons to fill the
    // pane when nearly empty. Capped at a row limit; beyond that the table
    // scrolls internally rather than growing without bound. Recomputed here,
    // as an on-demand table gets its rows after the widget was created.
    const int rows  = proxy_model_->rowCount();
    const int row_h = rows > 0
        ? std::max(table_view_->verticalHeader()->sectionSize(0),
                   table_view_->verticalHeader()->defaultSectionSize())
        : table_view_->verticalHeader()->defaultSectionSize();
    const int hdr_h = table_view_->horizontalHeader()->sizeHint().height();

    const int body_rows = std::min(rows, MaxVisibleRows);
    // Total height of the (capped) rows; use the exact sum when within cap.
    const int rows_h = (rows <= MaxVisibleRows)
        ? table_view_->verticalHeader()->length()
        : body_rows * row_h;
    const int hbar   = table_view_->horizontalScrollBar()->sizeHint().height();
    const int total  = hdr_h + rows_h + hbar + 2 * table_view_->frameWidth() + 2;

    // Fix the height to the content so the section lays the table out at its
    // natural size rather than stretching or squeezing it.
    table_view_->setMinimumHeight(total);
    table_view_->setMaximumHeight(total);
}

/**
 */
void SectionContentTableWidget::updateColumnVisibility()
{
    for (unsigned int c = 0; c < content_table_->numColumns(); ++c)
    {
        logdbg << "column " << c << " visible: " << content_table_->columnVisible(c);
        table_view_->setColumnHidden(c, !content_table_->columnVisible(c));
    }
}

/**
 */
void SectionContentTableWidget::updateToolBar()
{
    if (!col_group_toolbar_)
        return;

    col_group_toolbar_->clear();

    const auto& col_groups = content_table_->columnGroups();

    for (const auto& col_group : col_groups)
    {
        auto action = col_group_toolbar_->addAction(QString::fromStdString(col_group.first));
        action->setCheckable(true);
        action->setChecked(col_group.second.enabled);

        std::string name          = col_group.first;
        auto        content_table = content_table_;

        auto cb = [ content_table, name ] (bool ok)
        {
            content_table->enableColumnGroup(name, ok);
        };

        connect(action, &QAction::toggled, cb);
    }
}

/**
 */
QTableView* SectionContentTableWidget::tableView()
{
    return table_view_;
}

/**
 */
const QTableView* SectionContentTableWidget::tableView() const
{
    return table_view_;
}

/**
 */
void SectionContentTableWidget::clicked(const QModelIndex& index)
{
    //restored selection, not a click of the user
    if (restoring_selection_)
        return;

    loginf;

    if (!index.isValid())
    {
        loginf << "invalid index";
        return;
    }

    if (QApplication::mouseButtons() & Qt::RightButton)
    {
        loginf << "RMB click ignored";
        return;
    }

    auto const source_index = proxy_model_->mapToSource(index);
    traced_assert(source_index.isValid());

    traced_assert(source_index.row() >= 0);
    traced_assert(source_index.row() < (int)content_table_->numRows());

    last_clicked_row_index_ = source_index.row();

    //fire timer to perform delayed click action
    click_action_timer_.start();
}

/**
 */
void SectionContentTableWidget::performClickAction()
{
    loginf;

    //double click did not interrupt click action => perform
    if (!last_clicked_row_index_.has_value())
        return;

    unsigned int row_index = last_clicked_row_index_.value();
    last_clicked_row_index_.reset();

    //pass row to table and potentially trigger a viewable
    bool viewable_triggered = content_table_->clicked(row_index);

    //regain focus lost during potential reload
    if (viewable_triggered)
    {
        QApplication::processEvents();
        table_view_->setFocus();
    }
}

/**
 */
void SectionContentTableWidget::doubleClicked(const QModelIndex& index)
{
    loginf;

    //double click detected => interrupt any previously triggered click action
    click_action_timer_.stop();

    if (!index.isValid())
    {
        loginf << "invalid index";
        return;
    }

    auto const source_index = proxy_model_->mapToSource(index);
    traced_assert(source_index.isValid());

    traced_assert(source_index.row() >= 0);
    traced_assert(source_index.row() < (int)content_table_->numRows());

    loginf << "row " << source_index.row();

    unsigned int row_index = source_index.row();

    //pass row to table
    content_table_->doubleClicked(row_index);
}

/**
 */
void SectionContentTableWidget::customContextMenu(const QPoint& p)
{
    logdbg;

    QModelIndex index = table_view_->indexAt(p);
    if (!index.isValid())
        return;

    auto const source_index = proxy_model_->mapToSource(index);
    traced_assert(source_index.isValid());

    loginf << "row " << index.row() << " src " << source_index.row();

    traced_assert(source_index.row() >= 0);
    traced_assert(source_index.row() < (int)content_table_->numRows());

    unsigned int row_index = source_index.row();

    auto pos = table_view_->viewport()->mapToGlobal(p);

    //entries of the task result for the row, none for locked tables
    if (!menu_provider_ || content_table_->isLocked())
        return;

    QMenu menu;
    if (!menu_provider_->addRowEntries(menu, *content_table_->taskResult(), *content_table_, row_index, this) ||
        menu.actions().empty())
        return;

    menu.exec(pos);
}

/**
 * Adds the general actions of the table, its callbacks and the task result's entries.
 */
void SectionContentTableWidget::addTableActions(QMenu& menu)
{
    QAction* unused_action = menu.addAction("Show Unused");
    unused_action->setCheckable(true);
    unused_action->setChecked(content_table_->showUnused());
    connect(unused_action, &QAction::triggered, this, [ this ] { content_table_->toggleShowUnused(); });

    QAction* copy_action = menu.addAction("Copy Content");
    connect(copy_action, &QAction::triggered, this, &SectionContentTableWidget::copyContent);

    //callbacks registered by the task result
    const auto callback_names = content_table_->callBackNames();

    if (!callback_names.empty())
    {
        menu.addSeparator();

        for (const auto& name : callback_names)
        {
            QAction* action = menu.addAction(QString::fromStdString(name));

            auto runCallback = [ this, name ] ()
            {
                if (content_table_->callBackFileRequest(name))
                    runFileCallback(name);
                else
                    content_table_->executeCallback(name);
            };

            connect(action, &QAction::triggered, this, runCallback);
        }
    }

    //entries of the task result, none for locked tables
    if (menu_provider_ && !content_table_->isLocked())
        menu_provider_->addTableEntries(menu, *content_table_->taskResult(), *content_table_, this);
}

/**
 * Asks for the file of a file callback (save dialog), runs it and shows a failure.
 */
void SectionContentTableWidget::runFileCallback(const std::string& name)
{
    const auto* request = content_table_->callBackFileRequest(name);
    traced_assert(request);

    QFileDialog dialog(this);
    dialog.setFileMode(QFileDialog::AnyFile);
    dialog.setDirectory(QString::fromStdString(content_table_->lastUsedPath()));
    dialog.setNameFilter(QString::fromStdString(request->filter));
    dialog.setDefaultSuffix(QString::fromStdString(request->suffix));
    dialog.setAcceptMode(QFileDialog::AcceptMode::AcceptSave);

    if (dialog.exec() != QDialog::Accepted)
        return;

    QStringList file_names = dialog.selectedFiles();
    traced_assert(file_names.size() == 1);

    auto res = content_table_->executeFileCallback(name, file_names.at(0).toStdString());

    if (!res.ok())
        QMessageBox::critical(this, "Error", QString::fromStdString(res.error()));
}

/**
 * Copies all shown rows with the headings to the clipboard.
 */
void SectionContentTableWidget::copyContent()
{
    loginf;

    QApplication::clipboard()->setText(QString::fromStdString(content_table_->csvText()));
}

/**
 * Copies the selected row to the clipboard.
 */
void SectionContentTableWidget::copySelectedRow()
{
    loginf;

    const auto rows = table_view_->selectionModel()->selectedRows();
    if (rows.empty())
        return;

    QApplication::clipboard()->setText(QString::fromStdString(content_table_->rowCSV(rows.front().row(), false)));
}

/**
 */
void SectionContentTableWidget::updateOptionsMenu()
{
    if (!options_menu_ || 
        !content_table_)
        return;

    options_menu_->clear();
    addTableActions(*options_menu_);

    const auto& col_groups = content_table_->columnGroups();

    if (col_groups.size() > 0)
    {
        if (options_menu_->actions().count() > 0)
            options_menu_->addSeparator();

        auto column_menu = options_menu_->addMenu("Edit Columns");

        for (const auto& col_group : col_groups)
        {
            auto action = column_menu->addAction(QString::fromStdString(col_group.first));
            action->setCheckable(true);
            action->setChecked(col_group.second.enabled);

            std::string group_name    = col_group.first;
            auto        content_table = content_table_;

            auto cb = [ this, content_table, group_name ] (bool ok)
            {
                content_table->enableColumnGroup(group_name, ok);
                this->updateToolBar();
            };

            connect(action, &QAction::toggled, cb);
        }
    }
}

/**
 */
void SectionContentTableWidget::updateScrollBarV()
{
    //loginf;

    //on-demand rows not loaded yet => the range is not final. complete_ is only set by an on-demand load.
    if (content_table_->isOnDemand() && !content_table_->isComplete())
        return;

    //loginf << "applying new scroll limit: "
    //       << "v = " << (scroll_pos_v_.has_value() ? scroll_pos_v_.value() : -1);

    //configure vertical scroll bar position
    if (scroll_pos_v_.has_value() && scroll_pos_v_.value() > 0 && table_view_->verticalScrollBar()->isVisible())
    {
        loginf << "applying v limit " << scroll_pos_v_.value();
        table_view_->verticalScrollBar()->setValue(scroll_pos_v_.value());
        scroll_pos_v_.reset();
    }
}

/**
 */
void SectionContentTableWidget::updateScrollBarH()
{
    //loginf;

    //on-demand rows not loaded yet => the range is not final. complete_ is only set by an on-demand load.
    if (content_table_->isOnDemand() && !content_table_->isComplete())
        return;

    //loginf << "applying new scroll limit: "
    //      << "h = " << (scroll_pos_h_.has_value() ? scroll_pos_h_.value() : -1);

    //configure horizontal scroll bar position
    if (scroll_pos_h_.has_value() && scroll_pos_h_.value() > 0 && table_view_->horizontalScrollBar()->isVisible())
    {
        loginf << "applying h limit " << scroll_pos_h_.value();
        table_view_->horizontalScrollBar()->setValue(scroll_pos_h_.value());
        scroll_pos_h_.reset();
    }
}

/**
 * Source row of the selected row, -1 if none. Independent of sorting and the show unused filter.
 */
int SectionContentTableWidget::selectedRow() const
{
    const auto rows = table_view_->selectionModel()->selectedRows();
    if (rows.empty())
        return -1;

    const auto source_index = proxy_model_->mapToSource(rows.front());

    return source_index.isValid() ? source_index.row() : -1;
}

/**
 * Selects the pending source row once its row exists, dropped if it is not shown. No click action and
 * no scrolling to it, the scroll positions are restored on their own.
 */
void SectionContentTableWidget::applyPendingSelection()
{
    if (!pending_selected_row_.has_value())
        return;

    //on-demand rows not loaded yet => the reset which adds them calls again
    if (content_table_->isOnDemand() && !content_table_->isComplete())
        return;

    const int row = pending_selected_row_.value();
    pending_selected_row_.reset();

    if (row < 0 || row >= model_->rowCount(QModelIndex()))
        return;

    const QModelIndex proxy_index = proxy_model_->mapFromSource(model_->index(row, 0, QModelIndex()));
    if (!proxy_index.isValid())
        return;

    const bool auto_scroll = table_view_->hasAutoScroll();
    table_view_->setAutoScroll(false);
    restoring_selection_ = true;

    table_view_->selectionModel()->setCurrentIndex(proxy_index, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);

    restoring_selection_ = false;
    table_view_->setAutoScroll(auto_scroll);
}

/**
 */
int SectionContentTableWidget::scrollPosV() const
{
    if (table_view_ && table_view_->verticalScrollBar()->isVisible())
        return table_view_->verticalScrollBar()->value();
    
    return -1;
}

/**
 */
int SectionContentTableWidget::scrollPosH() const
{
    if (table_view_ && table_view_->horizontalScrollBar()->isVisible())
        return table_view_->horizontalScrollBar()->value();
    
    return -1;
}

/**
 */
bool SectionContentTableWidget::eventFilter(QObject *watched, QEvent *event)
{
    //react on showing the scroll bars
    if (table_view_ && watched == table_view_->verticalScrollBar() && event->type() == QEvent::Show)
        updateScrollBarV();
    if (table_view_ && watched == table_view_->horizontalScrollBar() && event->type() == QEvent::Show)
        updateScrollBarH();

    return false;
}

/**
 * State of the widget: scroll positions and selected row (table row). Sorting, show unused and column groups
 * are the table's own state, see SectionContentTable::jsonConfig().
 */
nlohmann::json SectionContentTableWidget::viewState() const
{
    nlohmann::json j;

    j[ FieldConfigScrollPosV  ] = scrollPosV();
    j[ FieldConfigScrollPosH  ] = scrollPosH();
    j[ FieldConfigSelectedRow ] = selectedRow();

    return j;
}

/**
 * Restores the state written by viewState(). The scroll positions are applied once the scroll bars are ready.
 */
void SectionContentTableWidget::setViewState(const nlohmann::json& j)
{
    //selected row, before the scroll positions
    if (j.contains(FieldConfigSelectedRow) && j[ FieldConfigSelectedRow ].get<int>() >= 0)
    {
        pending_selected_row_ = j[ FieldConfigSelectedRow ].get<int>();
        applyPendingSelection();
    }

    if (j.contains(FieldConfigScrollPosV) && j[ FieldConfigScrollPosV ].get<int>() >= 0)
        scroll_pos_v_ = j[ FieldConfigScrollPosV ].get<int>();

    if (j.contains(FieldConfigScrollPosH) && j[ FieldConfigScrollPosH ].get<int>() >= 0)
        scroll_pos_h_ = j[ FieldConfigScrollPosH ].get<int>();

    //try update the scroll bars in case they are already ready
    updateScrollBarV();
    updateScrollBarH();
}

/**
 * Shows the column group states of the table in the toolbar, e.g. after they were restored from a config.
 */
void SectionContentTableWidget::syncToolBar()
{
    if (!col_group_toolbar_)
        return;

    for (auto action : col_group_toolbar_->actions())
    {
        const std::string name = action->text().toStdString();
        if (!content_table_->hasColumnGroup(name))
            continue;

        //no toggle reaction, the table has the state already
        action->blockSignals(true);
        action->setChecked(content_table_->columnGroupEnabled(name));
        action->blockSignals(false);
    }
}

/**
 * Shows the sorting of the table's proxy in the header, e.g. after the table restored it from a config.
 */
void SectionContentTableWidget::syncSortIndicator()
{
    if (!proxy_model_ || !table_view_->isSortingEnabled())
        return;

    auto header = table_view_->horizontalHeader();

    //a click sorted the proxy and set the indicator already
    if (header->sortIndicatorSection() == proxy_model_->sortColumn() &&
        header->sortIndicatorOrder() == proxy_model_->sortOrder())
        return;

    //the table view's sort reaction finds the proxy sorted like this and does nothing
    header->setSortIndicator(proxy_model_->sortColumn(), proxy_model_->sortOrder());
}

}
