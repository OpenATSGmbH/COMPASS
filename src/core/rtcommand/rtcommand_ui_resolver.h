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
#include <vector>

class QObject;

namespace rtcommand
{

/**
 * Resolves the object paths of runtime commands below the widget roots (e.g. "mainwindow", "dialog",
 * "popup", "last_view"), installed by the UI host (IRTCommandHost::uiObjectResolver()).
 * - getCommandReceiver() resolves the data root "compass" itself and passes all other roots here
 * - without a resolver (headless) the widget roots are not resolvable
 */
class IUIObjectResolver
{
public:
    virtual ~IUIObjectResolver() = default;

    // path: the parts of the object path after the root
    virtual std::pair<FindObjectErrCode, QObject*> findUIObject(const std::string& root,
                                                               const std::vector<std::string>& path) = 0;
};

} // namespace rtcommand
