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

#include "basetablemodel.h"
#include "viewmanager.h"
#include "basetablewidget.h"
#include "buffer.h"
#include "buffer_utils.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/variable/variable.h"
#include "db_context_manager.h"
#include "datasourceremoteunit.h"
#include "global.h"
#include "tableview.h"
#include "tableviewdatasource.h"

#include "logger.h"
#include "stringconv.h"

#include "boost/date_time/posix_time/posix_time.hpp"

#include <QApplication>

#include <algorithm>

BaseBufferTableModel::BaseBufferTableModel(TableView& view, BaseBufferTableWidget* table_widget,
                                           TableViewDataSource& data_source)
    : QAbstractTableModel(table_widget),
      view_(view),
      table_widget_(table_widget),
      data_source_(data_source)
{
    connect(&data_source_, &TableViewDataSource::setChangedSignal,
            this, &BaseBufferTableModel::setChangedSlot);
}

BaseBufferTableModel::~BaseBufferTableModel() {}

void BaseBufferTableModel::setChangedSlot()
{
    // the sort column must follow its variable before the reset, else it points to
    // another variable or past the end of the set
    remapSortColumn();

    beginCustomResetModel();
    endCustomResetModel();
    traced_assert(table_widget_);
    table_widget_->resizeColumns();
}

int BaseBufferTableModel::rowCount(const QModelIndex& /*parent*/) const
{
    logdbg << "start " << dataRowCount();
    return dataRowCount();
}

int BaseBufferTableModel::columnCount(const QModelIndex& /*parent*/) const
{
    unsigned int count = prefixColumnCount() + dataColumnCount();
    logdbg << "start " << count;
    return count;
}

QVariant BaseBufferTableModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (role != Qt::DisplayRole && role != Qt::ToolTipRole && role != VariableNameRole)
        return QVariant();

    if (orientation == Qt::Horizontal)
    {
        logdbg << "section " << section;
        unsigned int col = section;

        if (col < prefixColumnCount())
            return role == Qt::ToolTipRole ? QVariant() : prefixColumnHeader(col);

        unsigned int data_col = col - prefixColumnCount();
        traced_assert(data_col < dataColumnCount());

        if (role == Qt::ToolTipRole)
            return dataColumnTooltip(data_col);

        if (role == VariableNameRole)
            return dataColumnHeader(data_col);

        return dataColumnDisplayName(data_col);
    }

    if (role != Qt::DisplayRole)
        return QVariant();
    else if (orientation == Qt::Vertical)
        return section;

    return QVariant();
}

Qt::ItemFlags BaseBufferTableModel::flags(const QModelIndex& index) const
{
    Qt::ItemFlags flags;

    if (index.column() == 0)
    {
        flags |= Qt::ItemIsEnabled;
        flags |= Qt::ItemIsUserCheckable;
        flags |= Qt::ItemIsEditable;
        // Must be selectable: otherwise QHeaderView::paintSection ->
        // QItemSelectionModel::columnIntersectsSelection(0) scans the whole selected
        // row-span looking for a selectable cell in column 0, finds none, and iterates
        // every selected row on each header repaint (seconds on a multi-million-row
        // table). With it selectable the check returns on the first row.
        flags |= Qt::ItemIsSelectable;
    }
    else
        return Qt::ItemIsEnabled | Qt::ItemIsSelectable;

    return flags;
}

QVariant BaseBufferTableModel::data(const QModelIndex& index, int role) const
{
    logdbg << "row " << index.row() << " col " << index.column();

    traced_assert(index.row() >= 0);
    traced_assert((unsigned int)index.row() < dataRowCount());

    RowData rd = resolveRow(index.row());
    unsigned int col = index.column();

    if (role == Qt::CheckStateRole)
    {
        if (col == 0)  // selected special case
        {
            traced_assert(rd.buffer->has<bool>(dbcontent_vars::selected_var_.name()));

            if (rd.buffer->get<bool>(dbcontent_vars::selected_var_.name()).isNull(rd.buffer_index))
                return Qt::Unchecked;

            if (rd.buffer->get<bool>(dbcontent_vars::selected_var_.name()).get(rd.buffer_index))
                return Qt::Checked;
            else
                return Qt::Unchecked;
        }
    }
    else if (role == Qt::DecorationRole)
    {
        if (col < prefixColumnCount())
            return prefixColumnDecoration(col, rd);
        return QVariant();
    }
    else if (role == Qt::DisplayRole)
    {
        traced_assert(rd.buffer);

        if (rd.buffer_index >= rd.buffer->size())
        {
            logerr << "index " << rd.buffer_index << " too large for "
                   << rd.dbcontent_name << " size " << rd.buffer->size();
            return QVariant();
        }

        // prefix columns (checkbox, DBContent name, etc.)
        if (col < prefixColumnCount())
            return prefixColumnData(col, rd);

        unsigned int data_col = col - prefixColumnCount();
        traced_assert(data_col < dataColumnCount());

        // resolve the variable for this column + dbcontent
        dbContent::Variable* variable = nullptr;
        if (!resolveVariable(data_col, rd.dbcontent_name, variable))
            return QString();

        traced_assert(variable);

        // check if property exists in buffer
        if (!rd.buffer->properties().hasProperty(variable->name()))
        {
            logdbg << "variable " << variable->name() << " not present in buffer";
            return QVariant();
        }

        // try special representation first
        std::string value_str;
        if (view_.settings().use_presentation_ &&
            getSpecialRepresentation(value_str, *variable, *rd.buffer, rd.buffer_index,
                                     view_.viewManager().dbContentManager(), view_.viewManager().dbContextManager()))
            return QString(value_str.c_str());

        // get value string via shared utility
        bool is_null = false;
        value_str = buffer_utils::getValueString(
            *variable, *rd.buffer, rd.buffer_index,
            view_.settings().use_presentation_, is_null);

        if (is_null)
            return QVariant();
        else
            return QString(value_str.c_str());
    }
    return QVariant();
}

bool BaseBufferTableModel::setData(const QModelIndex& index, const QVariant& value, int role)
{
    logdbg << "checked row " << index.row() << " col " << index.column();

    if (role == Qt::CheckStateRole && index.column() == 0)
    {
        QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));

        traced_assert(index.row() >= 0);
        traced_assert((unsigned int)index.row() < dataRowCount());

        RowData rd = resolveRow(index.row());

        traced_assert(rd.buffer);
        traced_assert(rd.buffer->has<bool>(dbcontent_vars::selected_var_.name()));

        if (value == Qt::Checked)
        {
            logdbg << "checked row index " << rd.buffer_index;
            rd.buffer->get<bool>(dbcontent_vars::selected_var_.name()).set(rd.buffer_index, true);
        }
        else
        {
            logdbg << "unchecked row index " << rd.buffer_index;
            rd.buffer->get<bool>(dbcontent_vars::selected_var_.name()).set(rd.buffer_index, false);
        }

        view_.emitSelectionChange();

        if (view_.settings().show_only_selected_)
            rebuild();
        else
        {
            // Tell the view the prefix-column cells on this row need a
            // refresh - other prefix columns (e.g. selection-yellow icon)
            // depend on the checkbox state.
            const int prefix_last = (int)prefixColumnCount() - 1;
            if (prefix_last > 0)
            {
                QModelIndex lhs = this->index(index.row(), 0);
                QModelIndex rhs = this->index(index.row(), prefix_last);
                emit dataChanged(lhs, rhs, {Qt::CheckStateRole, Qt::DecorationRole});
            }
        }

        QApplication::restoreOverrideCursor();
    }
    return true;
}

void BaseBufferTableModel::reset()
{
    beginCustomResetModel();
    endCustomResetModel();
}

void BaseBufferTableModel::beginCustomResetModel()
{
    resetting_model_ = true;
    beginResetModel();
}

void BaseBufferTableModel::endCustomResetModel()
{
    endResetModel();
    resetting_model_ = false;
}

void BaseBufferTableModel::exportJobDoneSlot()
{
    logdbg;
    emit exportDoneSignal(false);
}

bool BaseBufferTableModel::getSpecialRepresentation(std::string& repr,
                                                     dbContent::Variable& var,
                                                     Buffer& buffer,
                                                     unsigned int buffer_idx,
                                                     DBContentManager& dbcontent_man,
                                                     context::DBContextManager& ctx_man)
{
    auto data_type = var.dataType();
    std::string property_name = var.name();

    if (data_type != PropertyDataType::JSON)
        return false;

    if (var.representation() == dbContent::Variable::Representation::STANDARD)
        return false;

    if (buffer.get<nlohmann::json>(property_name).isNull(buffer_idx))
        return false;

    const auto& json_value = buffer.get<nlohmann::json>(property_name).getRef(buffer_idx);

    // resolve the row's data source id (used by row-aware representations like MLAT_RUS)
    unsigned int ds_id = 0;
    if (dbcontent_man.metaCanGetVariable(var.dbContentName(), dbcontent_vars::meta_var_ds_id_))
    {
        auto& ds_var = dbcontent_man.metaGetVariable(var.dbContentName(), dbcontent_vars::meta_var_ds_id_);
        if (buffer.hasAnyPropertyNamed(ds_var.name()))
        {
            auto& ds_vec = buffer.get<unsigned int>(ds_var.name());
            if (!ds_vec.isNull(buffer_idx))
                ds_id = ds_vec.get(buffer_idx);
        }
    }

    repr = var.getAsJSONRepresentationString(json_value, &ctx_man, ds_id);
    return true;
}

void BaseBufferTableModel::sort(int column, Qt::SortOrder order)
{
    // sort() can be called by Qt automatically after endResetModel() when sorting is enabled,
    // in which case resetting_model_ is true and cursor/reset are already managed by the caller
    if (resetting_model_)
    {
        sort_column_ = column;
        sort_order_ = order;
        updateSortVariable();
        sortRowIndexes();
        return;
    }

    sort_column_ = column;
    sort_order_ = order;
    updateSortVariable();

    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));

    boost::posix_time::ptime start_time = boost::posix_time::microsec_clock::local_time();

    unsigned int num_records = dataRowCount();

    if (num_records)
        loginf << "sorting column " << column << " with " << num_records << " records";

    beginCustomResetModel();
    sortRowIndexes();
    endCustomResetModel();

    boost::posix_time::ptime stop_time = boost::posix_time::microsec_clock::local_time();
    double elapsed_s = (stop_time - start_time).total_milliseconds() / 1000.0;

    if (num_records)
        loginf << "sorting done with " << num_records << " records in "
            << Utils::String::timeStringFromDouble(elapsed_s, true);

    QApplication::restoreOverrideCursor();
}

void BaseBufferTableModel::sortRowIndexes()
{
    // default no-op; subclasses override with type-specific sorting
}

void BaseBufferTableModel::updateSortVariable()
{
    sort_variable_.reset();

    if (sort_column_ < (int)prefixColumnCount())
        return;

    unsigned int data_col = (unsigned int)sort_column_ - prefixColumnCount();
    auto set = data_source_.getSet();

    if (data_col < set->getSize())
        sort_variable_ = set->variableDefinition(data_col);
}

void BaseBufferTableModel::remapSortColumn()
{
    if (sort_column_ < (int)prefixColumnCount()) // no sort or prefix column, unchanged by the set
        return;

    int new_sort_column = -1;

    if (sort_variable_)
    {
        auto definitions = data_source_.getSet()->definitions();
        auto it = std::find(definitions.begin(), definitions.end(), *sort_variable_);

        if (it != definitions.end())
            new_sort_column = (int)prefixColumnCount() + (int)(it - definitions.begin());
    }

    if (new_sort_column == sort_column_)
        return;

    if (new_sort_column < 0)
    {
        loginf << "sorted variable removed, clearing sort of column " << sort_column_;
        sort_variable_.reset();
    }
    else
    {
        loginf << "sorted variable moved from column " << sort_column_ << " to " << new_sort_column;
    }

    sort_column_ = new_sort_column;

    traced_assert(table_widget_);
    table_widget_->setSortIndicator(sort_column_, sort_order_);
}

