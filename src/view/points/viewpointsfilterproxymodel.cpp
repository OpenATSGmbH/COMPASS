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

#include "viewpointsfilterproxymodel.h"

ViewPointsFilterProxyModel::ViewPointsFilterProxyModel(int type_column, int status_column, QObject* parent)
    : QSortFilterProxyModel(parent), type_column_(type_column), status_column_(status_column)
{
}

void ViewPointsFilterProxyModel::setHiddenTypes(const QStringList& types)
{
    hidden_types_ = QSet<QString>(types.begin(), types.end());
    invalidateFilter();
}

void ViewPointsFilterProxyModel::setHiddenStatuses(const QStringList& statuses)
{
    hidden_statuses_ = QSet<QString>(statuses.begin(), statuses.end());
    invalidateFilter();
}

bool ViewPointsFilterProxyModel::filterAcceptsRow(int source_row, const QModelIndex& source_parent) const
{
    return !isHidden(source_row, source_parent, type_column_, hidden_types_)
        && !isHidden(source_row, source_parent, status_column_, hidden_statuses_);
}

bool ViewPointsFilterProxyModel::isHidden(int source_row, const QModelIndex& source_parent, int column,
                                          const QSet<QString>& hidden) const
{
    if (hidden.isEmpty())
        return false;

    QString value = sourceModel()->index(source_row, column, source_parent).data(filterRole()).toString();

    return hidden.contains(value);
}
