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

#include "iviewlayerpanel.h"

#include <QObject>
#include <QPointer>

class ViewModel;
class ViewLayerTreeModel;

/**
 * The layer panel of a view model (IViewLayerPanel) over a layer tree model.
 * - attaches itself to the view model, detaches when destroyed
 * - child of the layer tree model, goes with it
 * - Panel: the data rows follow the model's layer snapshots, visibility changes reach the model
 * - DataLifecycle: only data clear, reload, complete and session close (e.g. the geographic view,
 *   which fills its data rows itself)
 */
class ViewLayerPanelAdapter : public QObject, public IViewLayerPanel
{
public:
    enum class Mode
    {
        Panel,
        DataLifecycle
    };

    ViewLayerPanelAdapter(ViewModel& model,
                          ViewLayerTreeModel& layer_model,
                          Mode mode);
    virtual ~ViewLayerPanelAdapter();

    void dataCleared() override final;
    void dataReloadStarted() override final;
    void dataReloadFinished() override final;
    void setDataComplete(bool complete) override final;
    void updateLayers(const LayerSnapshots& layers, bool content_final) override final;
    void sessionClosed() override final;

    std::set<std::string> hiddenIds() const override final;

private:
    QPointer<ViewModel> model_;       // may go before the panel
    ViewLayerTreeModel& layer_model_;
    Mode                mode_;
};
