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

#include "iappui.h"

#include <string>

class AppState;

/**
 * Helpers for data code to reach the user interface of the UI host (IAppUI, installed in AppState).
 * - without an installed UI (headless) they run without dialogs and log instead
 * - main thread only
 * - running async tasks: app_ui::runTask() in job/appuitask.h
 */
namespace app_ui
{

bool askYesNo(AppState& app_state,
              const std::string& title,
              const std::string& text,
              bool default_answer);

}

/**
 * Progress display of an operation (RAII).
 * - shown by the installed UI as configured in the ProgressSettings, logged coarsely without a UI
 * - ends on destruction unless finished before
 */
class ProgressScope
{
public:
    ProgressScope(AppState& app_state, const ProgressSettings& settings);
    virtual ~ProgressScope();

    ProgressScope(const ProgressScope&) = delete;
    ProgressScope& operator=(const ProgressScope&) = delete;

    void setValue(int value);
    void setText(const std::string& text);
    bool cancelRequested() const;
    void finish(ProgressSettings::CloseMode close_mode = ProgressSettings::CloseMode::Auto,
                const std::string& text = "");

    bool hasUI() const { return ui_ != nullptr; }

private:
    IAppUI*      ui_             = nullptr;
    unsigned int id_             = 0;
    std::string  title_;
    int          steps_          = 0;
    int          logged_percent_ = 0;     // last logged progress in percent (without UI)
    bool         finished_       = false;
};

/**
 * Wait cursor while in scope (RAII), nothing without an installed UI.
 */
class BusyScope
{
public:
    BusyScope(const AppState& app_state);
    virtual ~BusyScope();

    BusyScope(const BusyScope&) = delete;
    BusyScope& operator=(const BusyScope&) = delete;

private:
    IAppUI* ui_ = nullptr;
};
