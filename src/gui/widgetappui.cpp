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

#include "widgetappui.h"
#include "progressview.h"
#include "asynctaskdialog.h"
#include "dialogs.h"
#include "questiondialog.h"

#include "traced_assert.h"

#include <QApplication>

/**
 */
WidgetAppUI::WidgetAppUI() = default;

/**
 * Notice: progress displays still open are closed with their views.
 */
WidgetAppUI::~WidgetAppUI() = default;

/**
 * Runs the task with its progress dialog (AsyncTaskDialog).
 */
bool WidgetAppUI::runTask(AsyncTask& task, bool auto_close)
{
    return AsyncTaskDialog::run(task, auto_close);
}

/**
 * Creates the standard view of the style.
 */
std::unique_ptr<ProgressView> WidgetAppUI::createView(const ProgressSettings& settings)
{
    QWidget* parent = Dialogs::statusDialogParent();

    if (settings.style == ProgressSettings::Style::WaitBox)
        return std::unique_ptr<ProgressView>(new WaitBoxView(settings, parent));

    return std::unique_ptr<ProgressView>(new ProgressDialogView(settings, parent));
}

/**
 */
ProgressView& WidgetAppUI::view(unsigned int id) const
{
    auto it = progress_.find(id);
    traced_assert(it != progress_.end());
    traced_assert(it->second.view);

    return *it->second.view;
}

/**
 */
unsigned int WidgetAppUI::progressBegin(const ProgressSettings& settings)
{
    if (settings.busy_cursor)
        QApplication::setOverrideCursor(Qt::WaitCursor);

    unsigned int id = next_id_++;

    auto& progress = progress_[ id ];
    progress.busy_cursor = settings.busy_cursor;
    progress.view        = createView(settings);

    traced_assert(progress.view);

    return id;
}

/**
 */
void WidgetAppUI::progressSetValue(unsigned int id, int value)
{
    view(id).setValue(value);
}

/**
 */
void WidgetAppUI::progressSetText(unsigned int id, const std::string& text)
{
    view(id).setText(text);
}

/**
 */
bool WidgetAppUI::progressCancelRequested(unsigned int id) const
{
    return view(id).cancelRequested();
}

/**
 */
void WidgetAppUI::progressEnd(unsigned int id,
                              ProgressSettings::CloseMode close_mode,
                              const std::string& text)
{
    auto it = progress_.find(id);
    traced_assert(it != progress_.end());

    it->second.view->end(close_mode, text);

    if (it->second.busy_cursor)
        QApplication::restoreOverrideCursor();

    progress_.erase(it);
}

/**
 * Notice: the question dialog has its own default button (No), the default answer applies only without interaction.
 */
bool WidgetAppUI::askYesNo(const std::string& title,
                           const std::string& text,
                           bool default_answer)
{
    return QuestionDialog::ask(nullptr,
                               QString::fromStdString(title),
                               QString::fromStdString(text),
                               default_answer);
}

/**
 */
void WidgetAppUI::busy(bool on)
{
    if (on)
        QApplication::setOverrideCursor(Qt::WaitCursor);
    else
        QApplication::restoreOverrideCursor();
}
