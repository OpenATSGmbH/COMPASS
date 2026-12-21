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

#include <QDialog>

class AsyncTask;

class QProgressBar;
class QLabel;
class QPushButton;

/**
 * A dialog showing task progress during the execution of an AsyncTask.
 * - run() executes a task with the dialog: for UI-only code (widgets, test labs); code that must also work
 *   without a UI uses app_ui::runTask()
*/
class AsyncTaskDialog : public QDialog
{
public:
    AsyncTaskDialog(AsyncTask* task,
                    bool auto_close = true,
                    QWidget* parent = nullptr);
    virtual ~AsyncTaskDialog();

    static bool run(AsyncTask& task,
                    bool auto_close = true,
                    QWidget* parent = nullptr);

private:
    void updateState();
    void updateProgress();
    void createUI();

    void setProgressMin();
    void setProgressMax();
    void setProgressBusy();

    void setButtonCancel();
    void setButtonClose();
    void setButtonCancelling();

    void cancelButtonPressed();

    AsyncTask*    task_          = nullptr;
    bool          auto_close_    = true;

    QProgressBar* progress_bar_  = nullptr;
    QLabel*       msg_label_     = nullptr;
    QPushButton*  cancel_button_ = nullptr;
};
