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

#include <string>

class AsyncTask;

/**
 * Settings of a progress display, opened via IAppUI::progressBegin().
 * - shown with a standard view of the given style
 * - holds everything the display looks and behaves like, so the installed UI reproduces it exactly
 */
struct ProgressSettings
{
    enum class Style
    {
        ProgressDialog, // progress dialog with bar, label and optional cancel button
        WaitBox         // message box without buttons
    };

    enum class CloseMode
    {
        Auto,       // closed when the operation ends
        WaitForUser // stays open after the operation, closed by the user
    };

    Style       style           = Style::ProgressDialog;
    int         steps           = 0;             // number of steps, 0 = busy indicator

    std::string title;
    std::string text;
    bool        text_left_aligned = false;       // text aligned left instead of centered

    bool        cancellable       = false;
    std::string cancel_text       = "Cancel";

    bool        modal             = true;
    int         show_delay_ms     = 0;           // dialog shown only if still open after this time in ms (0 = at once)
    bool        busy_cursor       = false;       // wait cursor while the display is open
    int         min_width         = 0;           // minimum dialog width in pixels (0 = default)
};

/**
 * User interface functions that data code reaches via AppState::appUI().
 * - installed by the UI host (main window), not present in headless mode
 * - data code uses the helpers in job/appui.h, which handle a missing UI
 * - all functions are called in the main thread
 */
class IAppUI
{
public:
    virtual ~IAppUI() = default;

    virtual bool runTask(AsyncTask& task, bool auto_close) = 0;

    virtual unsigned int progressBegin(const ProgressSettings& settings) = 0;
    virtual void progressSetValue(unsigned int id, int value) = 0;
    virtual void progressSetText(unsigned int id, const std::string& text) = 0;
    virtual bool progressCancelRequested(unsigned int id) const = 0;
    virtual void progressEnd(unsigned int id,
                             ProgressSettings::CloseMode close_mode,
                             const std::string& text) = 0;

    virtual bool askYesNo(const std::string& title,
                          const std::string& text,
                          bool default_answer) = 0;

    virtual void busy(bool on) = 0; // wait cursor, calls are stacked
};
