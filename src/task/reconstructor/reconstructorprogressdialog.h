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

#include "compass_task_export.h"

#include <QProgressDialog>

class ReconstructorTask;

/**
 * Progress of a reconstruction run, opened by the UI host on the task's progress signals.
 * - rich text label with the task's progress text, modal only for runs with user interaction
 * - "Cancel" once the task allows it, "OK" after the run is done (closes the dialog)
 * - a cancel shows a "Cancelling" box while the task stops the run
 */
class COMPASS_TASK_API ReconstructorProgressDialog : public QProgressDialog
{
    Q_OBJECT

public:
    ReconstructorProgressDialog(ReconstructorTask& task, QWidget* parent = nullptr);
    virtual ~ReconstructorProgressDialog();

    void updateProgress(); // reads the task's progress

private:
    void cancelSlot();

    ReconstructorTask& task_;

    bool cancel_connected_ = false; // cancel button added and connected
    bool finished_         = false; // the run's end is shown, later runs are not followed
    bool closing_          = false; // "OK" or cancel handled, the dialog goes away
};
