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

#include <QColor>
#include <QVariant>

#include <string>

/**
 * Abstract view-supplied adapter for the leaf payload of a DBContent row.
 *
 * Owned by the view (typically one-per-series in a vector kept alive for the
 * lifetime of the model). The DBContentLeafItem stores a raw pointer
 * back into this and forwards visibility / custom-column queries.
 *
 * Notes:
 *  - color() is read when the leaf gets the payload (construction or rebind on
 *    an update); a color mode change updates the tree with new payloads.
 *  - setVisible is called on every effective-hidden-state change and on rebind.
 *  - own header without the layer tree items: the view models create payloads (ViewLayerSnapshot)
 *    without knowing the layer panel
 */
class DBContentLeafPayload
{
public:
    virtual ~DBContentLeafPayload() = default;

    virtual std::string name() const = 0;
    virtual unsigned int count() const = 0;
    virtual unsigned int nullCount() const { return 0; }

    virtual QColor color() const = 0;
    /// Push visibility through to the underlying data (e.g. DataSeries::visible).
    virtual void setVisible(bool) = 0;

    /// Stable id of the layer (leaf key, effective-hidden ids for the view's data
    /// filter). Empty string = no id.
    virtual std::string persistenceId() const = 0;

    /// Optional per-column data. `view_col_idx` is the zero-based index of
    /// the custom column as registered by the view (i.e. model column minus 2).
    virtual QVariant customColumn(int /*view_col_idx*/) const { return {}; }
};
