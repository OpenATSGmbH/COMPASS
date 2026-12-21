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

#include "appui.h"

#include "appstate.h"

#include "logger.h"

#include <algorithm>

namespace app_ui
{

/**
 * Asks the user if a UI is installed and user interactions are allowed, otherwise returns the default answer.
 */
bool askYesNo(AppState& app_state,
              const std::string& title,
              const std::string& text,
              bool default_answer)
{
    if (app_state.appUI() && app_state.allowUserInteractions())
        return app_state.appUI()->askYesNo(title, text, default_answer);

    logwrn << "'" << title << "': " << text << " - no user interaction, using default answer '"
           << (default_answer ? "yes" : "no") << "'";

    return default_answer;
}

}

/***************************************************************************
 * ProgressScope
 ***************************************************************************/

/**
 */
ProgressScope::ProgressScope(AppState& app_state, const ProgressSettings& settings)
:   ui_   (app_state.appUI())
,   title_(settings.title  )
,   steps_(settings.steps  )
{
    if (ui_)
        id_ = ui_->progressBegin(settings);
    else
        loginf << "'" << title_ << "' started" << (settings.text.empty() ? "" : ": " + settings.text);
}

/**
 */
ProgressScope::~ProgressScope()
{
    if (!finished_)
        finish();
}

/**
 * Notice: without a UI the progress is logged in steps of 10 percent.
 */
void ProgressScope::setValue(int value)
{
    if (ui_)
    {
        ui_->progressSetValue(id_, value);
        return;
    }

    if (steps_ <= 0)
        return;

    const int percent = std::min(100, std::max(0, 100 * value / steps_));

    if (percent >= logged_percent_ + 10)
    {
        logged_percent_ = percent - percent % 10;
        loginf << "'" << title_ << "' " << logged_percent_ << "%";
    }
}

/**
 */
void ProgressScope::setText(const std::string& text)
{
    if (ui_)
        ui_->progressSetText(id_, text);
    else
        logdbg << "'" << title_ << "': " << text;
}

/**
 */
bool ProgressScope::cancelRequested() const
{
    return ui_ ? ui_->progressCancelRequested(id_) : false;
}

/**
 */
void ProgressScope::finish(ProgressSettings::CloseMode close_mode, const std::string& text)
{
    if (finished_)
        return;

    finished_ = true;

    if (ui_)
        ui_->progressEnd(id_, close_mode, text);
    else
        loginf << "'" << title_ << "' done" << (text.empty() ? "" : ": " + text);
}

/***************************************************************************
 * BusyScope
 ***************************************************************************/

/**
 */
BusyScope::BusyScope(const AppState& app_state)
:   ui_(app_state.appUI())
{
    if (ui_)
        ui_->busy(true);
}

/**
 */
BusyScope::~BusyScope()
{
    if (ui_)
        ui_->busy(false);
}
