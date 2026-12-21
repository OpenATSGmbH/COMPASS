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

#include "rtcommand_ui_resolver.h"

class ViewDeckManager;

/**
 * Resolves the widget roots of the runtime command object paths (IUIObjectResolver).
 * - mainwindow, dialog, popup, popup<N>, toplevel.<name>, focus
 * - window<N>, last_window, last_view: view windows and views of the deck manager
 * - owned by MainWindow, installed in COMPASS while the main window exists
 */
class WidgetObjectResolver : public rtcommand::IUIObjectResolver
{
public:
    WidgetObjectResolver(ViewDeckManager& deck_manager);
    virtual ~WidgetObjectResolver() = default;

    std::pair<rtcommand::FindObjectErrCode, QObject*> findUIObject(const std::string& root,
                                                                   const std::vector<std::string>& path) override final;

private:
    ViewDeckManager& deck_manager_;
};
