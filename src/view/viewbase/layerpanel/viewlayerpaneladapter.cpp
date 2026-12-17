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

#include "viewlayerpaneladapter.h"
#include "viewlayertreemodel.h"
#include "viewlayersnapshot.h"
#include "viewmodel.h"

#include "logger.h"

/**
 * Notice: attaching rebuilds the model's layers, which already reach this panel.
 */
ViewLayerPanelAdapter::ViewLayerPanelAdapter(ViewModel& model,
                                             ViewLayerTreeModel& layer_model,
                                             Mode mode)
:   QObject     (&layer_model)
,   model_      (&model)
,   layer_model_(layer_model)
,   mode_       (mode)
{
    if (mode_ == Mode::Panel)
    {
        connect(&layer_model_, &LayerTreeModel::hiddenChangedSignal, this, [ this ] ()
        {
            if (model_)
                model_->layerPanelHiddenChanged(this);
        });
    }

    model.attachLayerPanel(this);
}

/**
 * Notice: runs while the layer tree model is destroyed (child of it) => touches only the view model.
 */
ViewLayerPanelAdapter::~ViewLayerPanelAdapter()
{
    if (model_)
        model_->detachLayerPanel(this);
}

/**
 * No reload follows => the data rows go (forgotten), a reload keeps them stale until its data arrives.
 */
void ViewLayerPanelAdapter::dataCleared()
{
    if (!layer_model_.dataReloading())
        layer_model_.clearDataSubtree();
}

/**
 */
void ViewLayerPanelAdapter::dataReloadStarted()
{
    layer_model_.beginDataReload();
}

/**
 * Stale data rows left after the data was loaded (the model updated nothing) are removed.
 */
void ViewLayerPanelAdapter::dataReloadFinished()
{
    if (!layer_model_.dataReloading())
        return;

    logwrn << "data rows not updated by the reload, removing them";

    layer_model_.clearDataSubtree();
}

/**
 */
void ViewLayerPanelAdapter::setDataComplete(bool complete)
{
    layer_model_.setDataComplete(complete);
}

/**
 * The data subtree is updated in place from the snapshots, the leaves point at them afterwards.
 */
void ViewLayerPanelAdapter::updateLayers(const LayerSnapshots& layers, bool content_final)
{
    if (mode_ != Mode::Panel)
        return;

    std::vector<DBContentRootItem::LeafEntry>    entries;
    std::vector<DBContentRootItem::TopLeafEntry> top_leaves;
    entries.reserve(layers.size());

    for (const auto& layer : layers)
    {
        const auto& id = layer->id();

        if (layer->isTopLeaf())
            top_leaves.push_back({ id.dbcontent, layer.get() });
        else
            entries.push_back({ id.ds_type, id.ds_name, id.line, id.dbcontent, layer.get() });
    }

    layer_model_.updateDataSubtree(entries, top_leaves, content_final);
}

/**
 * The hidden-layer memory is per database session.
 */
void ViewLayerPanelAdapter::sessionClosed()
{
    layer_model_.state().clear();
}

/**
 */
std::set<std::string> ViewLayerPanelAdapter::hiddenIds() const
{
    if (mode_ != Mode::Panel)
        return {};

    return layer_model_.state().hiddenIds();
}
