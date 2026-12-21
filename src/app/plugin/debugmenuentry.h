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

#include <functional>
#include <string>
#include <vector>

/**
 * Entry of the Debug menu (e.g. a test of a test lab), provided by plugins and the app hooks.
 * - MainWindow builds the menu from the entries, in list order; entries with the same path share their submenus
 */
struct DebugMenuEntry
{
    std::vector<std::string> menu_path; // submenus below the Debug menu, e.g. { "Test Labs", "DuckDB" }
    std::string              name;      // action text
    std::function<void()>    run;       // called when the action is triggered
};

typedef std::vector<DebugMenuEntry> DebugMenuEntries;
