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

#include <map>
#include <memory>
#include <string>

class ProgressView;

/**
 * Widget implementation of IAppUI, installed in AppState by the UI host.
 * - standard progress views (progress dialog, wait box)
 * - dialogs are parented to Dialogs::statusDialogParent() (centered over the main window)
 */
class WidgetAppUI : public IAppUI
{
public:
    WidgetAppUI();
    virtual ~WidgetAppUI();

    bool runTask(AsyncTask& task, bool auto_close) override final;

    unsigned int progressBegin(const ProgressSettings& settings) override final;
    void progressSetValue(unsigned int id, int value) override final;
    void progressSetText(unsigned int id, const std::string& text) override final;
    bool progressCancelRequested(unsigned int id) const override final;
    void progressEnd(unsigned int id,
                     ProgressSettings::CloseMode close_mode,
                     const std::string& text) override final;

    bool askYesNo(const std::string& title,
                  const std::string& text,
                  bool default_answer) override final;

    void busy(bool on) override final;

private:
    struct Progress
    {
        std::unique_ptr<ProgressView> view;
        bool                          busy_cursor = false;
    };

    std::unique_ptr<ProgressView> createView(const ProgressSettings& settings);
    ProgressView& view(unsigned int id) const;

    std::map<unsigned int, Progress> progress_;   // open progress displays by id
    unsigned int                     next_id_ = 1;
};
