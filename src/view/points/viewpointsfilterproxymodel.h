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

#include <QSet>
#include <QSortFilterProxyModel>
#include <QStringList>

class ViewPointsFilterProxyModel : public QSortFilterProxyModel
{
public:
    ViewPointsFilterProxyModel(int type_column, int status_column, QObject* parent = nullptr);

    void setHiddenTypes(const QStringList& types);
    void setHiddenStatuses(const QStringList& statuses);

protected:
    bool filterAcceptsRow(int source_row, const QModelIndex& source_parent) const override;

private:
    bool isHidden(int source_row, const QModelIndex& source_parent, int column,
                  const QSet<QString>& hidden) const;

    int type_column_;
    int status_column_;

    QSet<QString> hidden_types_;
    QSet<QString> hidden_statuses_;
};
