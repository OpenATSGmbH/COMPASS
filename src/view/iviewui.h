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

#include "appmode.h"
#include "configurable.h"
#include "dbcontent/variable/variableset.h"

#include <functional>
#include <string>
#include <vector>

class DBContentDataSet;

/**
 * The views as seen by the data part of the view system (ViewManager::setViewUI()), implemented by the UI
 * (ViewDeckManager), absent headless.
 * - each call covers all views, synchronously on the main thread, in the order the data part makes them
 * - the views report the end of their asynchronous processing back to the data part
 *   (ViewManager::viewProcessingStarted() / viewProcessingFinished() / viewRemoved())
 * - creates and owns the UI children stored in the data part's configuration (containers, windows, generator)
 */
class IViewUI
{
public:
    typedef std::function<void(bool pending)> ViewDoneFunc; // called after each view, pending = still processing asynchronously

    virtual ~IViewUI() = default;

    virtual GenerateResult createChild(nlohmann::json& child_json) = 0; // a UI child of the data part's configuration
    virtual void close() = 0;                                           // deletes the UI children, before the managers go

    virtual void loadingStarted() = 0;
    virtual void updateFromSource(const DBContentDataSet& source,
                                  const std::vector<std::string>& names,
                                  bool reset,
                                  bool last,
                                  bool live_running) = 0; // live_running => only the views following live data
    virtual void loadingDone(const ViewDoneFunc& view_done) = 0; // view_done may be empty (no progress)

    virtual void beginDataReload() = 0; // a reload follows the next clear
    virtual void clearData() = 0;

    virtual void databaseOpened() = 0;
    virtual void databaseClosed() = 0;
    virtual void appModeSwitch(AppMode app_mode_previous, AppMode app_mode_current) = 0;

    virtual dbContent::VariableSet readSet(const std::string& dbcontent_name) const = 0; // union of all views
    virtual bool hasPendingProcessing() const = 0;                                      // any view
    virtual bool reloadNeeded() const = 0;                                              // any view
    virtual unsigned int numViews() const = 0;
};
