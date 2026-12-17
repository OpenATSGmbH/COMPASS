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

#include "task.h"
#include "taskmanager.h"

#include "appstate.h"

/**
 * Notice: the task's own flag is set by the runtime commands (false) and by the UI host (true) before a run,
 * the app state flag is false while a runtime command executes and during a headless run.
 */
bool Task::allowUserInteractions() const
{
    return allow_user_interactions_ && task_manager_.appState().allowUserInteractions();
}
