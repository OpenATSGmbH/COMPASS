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

#include <memory>
#include <set>
#include <string>
#include <vector>

class ViewLayerSnapshot;

/**
 * The layer panel as seen by a view model (ViewModel::attachLayerPanel()), implemented by the UI
 * (ViewLayerPanelAdapter over the layer tree model).
 * - the model calls it where its layer data changes, synchronously on the main thread
 * - the data rows point at the snapshots passed to updateLayers() until the next update
 */
class IViewLayerPanel
{
public:
    typedef std::vector<std::unique_ptr<ViewLayerSnapshot>> LayerSnapshots;

    virtual ~IViewLayerPanel() = default;

    virtual void dataCleared() = 0;                 // no reload follows: the data rows go, before the payloads are released
    virtual void dataReloadStarted() = 0;           // the data rows stay stale until the reload's data arrives
    virtual void dataReloadFinished() = 0;          // the load ended: data rows the reload did not update go
    virtual void setDataComplete(bool complete) = 0; // the view's data set is final (source finalize received)

    // the data rows follow the snapshots; content_final => display not from the loaded data (e.g. an annotation)
    virtual void updateLayers(const LayerSnapshots& layers, bool content_final) = 0;

    virtual void sessionClosed() = 0; // database closed: the hidden-layer memory of the session is forgotten

    virtual std::set<std::string> hiddenIds() const = 0; // effective-hidden layer ids, current state
};
