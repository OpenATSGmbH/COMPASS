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

#include "find_error_code.h"

#include <string>
#include <utility>

class AppState;
class Configurable;

namespace rtcommand
{

class IUIObjectResolver;

/**
 * The application as seen by the runtime command execution (runner, wait conditions, object lookup).
 * - object lookup roots of the command receivers: the configuration tree, the widget roots through the
 *   resolver installed by the UI host
 * - whether commands have to wait for the views
 * - implemented by COMPASS
 */
class IRTCommandHost
{
public:
    virtual ~IRTCommandHost() = default;

    virtual AppState& appState() = 0;

    // object lookup roots
    virtual std::pair<FindObjectErrCode, Configurable*> findConfigurable(const std::string& path) = 0; // below the root configurable
    virtual IUIObjectResolver* uiObjectResolver() = 0; // widget roots, installed by the UI host (nullptr headless)

    // true while the views process data => commands are deferred
    virtual bool viewsBusy() = 0;
};

} // namespace rtcommand
