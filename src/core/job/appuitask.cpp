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

#include "appuitask.h"
#include "asynctask.h"

#include "appstate.h"
#include "iappui.h"

#include "logger.h"

namespace app_ui
{

/**
 * Runs the task in a worker thread, with the progress display of the installed UI.
 * Without a UI it waits for the task while processing events.
 */
bool runTask(AppState& app_state,
             AsyncTask& task,
             bool auto_close)
{
    if (app_state.appUI())
        return app_state.appUI()->runTask(task, auto_close);

    loginf << "running '" << task.title().toStdString() << "'";

    return task.runAsync();
}

}
