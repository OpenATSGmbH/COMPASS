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

#include "catch.hpp"

#include "viewpointsfilterproxymodel.h"

#include <QStandardItemModel>

namespace
{

const int TypeColumn   = 0;
const int StatusColumn = 1;

void addRow(QStandardItemModel& model, const QString& type, const QString& status)
{
    model.appendRow({new QStandardItem(type), new QStandardItem(status)});
}

QStringList visibleRows(const ViewPointsFilterProxyModel& proxy)
{
    QStringList rows;
    for (int r = 0; r < proxy.rowCount(); ++r)
        rows.append(proxy.index(r, TypeColumn).data().toString() + "/"
                    + proxy.index(r, StatusColumn).data().toString());
    return rows;
}

} // namespace

TEST_CASE("View point types with special characters filter by exact name", "[viewpoint]")
{
    QStandardItemModel model;
    addRow(model, "Plain", "open");
    addRow(model, "Gap (MLAT)", "open");
    addRow(model, "a+b", "open");
    addRow(model, "A.B", "open");
    addRow(model, "AxB", "open");

    ViewPointsFilterProxyModel proxy(TypeColumn, StatusColumn);
    proxy.setSourceModel(&model);

    REQUIRE(visibleRows(proxy) == QStringList({"Plain/open", "Gap (MLAT)/open", "a+b/open",
                                               "A.B/open", "AxB/open"}));

    proxy.setHiddenTypes({"AxB"});
    REQUIRE(visibleRows(proxy) == QStringList({"Plain/open", "Gap (MLAT)/open", "a+b/open", "A.B/open"}));

    proxy.setHiddenTypes({"Gap (MLAT)", "a+b"});
    REQUIRE(visibleRows(proxy) == QStringList({"Plain/open", "A.B/open", "AxB/open"}));

    proxy.setHiddenTypes({"Plain", "Gap (MLAT)", "a+b", "A.B", "AxB"});
    REQUIRE(proxy.rowCount() == 0);

    proxy.setHiddenTypes({});
    REQUIRE(proxy.rowCount() == 5);
}

TEST_CASE("View point type and status filters apply together", "[viewpoint]")
{
    QStandardItemModel model;
    addRow(model, "Gap", "open");
    addRow(model, "Gap", "closed");
    addRow(model, "Jump", "open");
    addRow(model, "Jump", "closed");

    ViewPointsFilterProxyModel proxy(TypeColumn, StatusColumn);
    proxy.setSourceModel(&model);

    proxy.setHiddenTypes({"Gap"});
    proxy.setHiddenStatuses({});
    REQUIRE(visibleRows(proxy) == QStringList({"Jump/open", "Jump/closed"}));

    proxy.setHiddenStatuses({"closed"});
    REQUIRE(visibleRows(proxy) == QStringList({"Jump/open"}));

    proxy.setHiddenTypes({});
    REQUIRE(visibleRows(proxy) == QStringList({"Gap/open", "Jump/open"}));
}

TEST_CASE("View points of a type added after filtering stay visible", "[viewpoint]")
{
    QStandardItemModel model;
    addRow(model, "Gap", "open");

    ViewPointsFilterProxyModel proxy(TypeColumn, StatusColumn);
    proxy.setSourceModel(&model);
    proxy.setHiddenTypes({"Gap"});

    addRow(model, "New Type", "open");
    REQUIRE(visibleRows(proxy) == QStringList({"New Type/open"}));
}
