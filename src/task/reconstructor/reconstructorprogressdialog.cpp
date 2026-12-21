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

#include "reconstructorprogressdialog.h"
#include "reconstructortask.h"

#include "dialogs.h"
#include "async.h"
#include "logger.h"

#include <QLabel>
#include <QMessageBox>
#include <QPushButton>

/**
 */
ReconstructorProgressDialog::ReconstructorProgressDialog(ReconstructorTask& task, QWidget* parent)
:   QProgressDialog("Reconstructing...", "Cancel", 0, 100, parent)
,   task_(task)
{
    QLabel* tmp_label = new QLabel();
    tmp_label->setTextFormat(Qt::RichText);

    setObjectName("reconstruction_progress_dialog");
    setWindowTitle("Reconstructing References");
    setMinimumWidth(600);
    setLabel(tmp_label);
    setAutoClose(false);
    setAutoReset(false);
    setCancelButton(nullptr);
    // modal only for interactive runs: modality makes the window manager re-assert
    // focus on the dialog whenever its geometry changes, and the label (elapsed/
    // remaining times, association table) resizes it on every progress update -
    // in batch runs that steals os focus from other applications all the time
    setModal(task_.allowUserInteractions());
    // do not steal os focus from other applications when popping up
    setAttribute(Qt::WA_ShowWithoutActivating, true);

    setLabelText(task_.progressText());
}

/**
 */
ReconstructorProgressDialog::~ReconstructorProgressDialog() = default;

/**
 */
void ReconstructorProgressDialog::updateProgress()
{
    if (closing_ || finished_)
        return;

    // enable canceling - interactive runs only: in batch runs a stray keystroke
    // landing in the (focus-stealing) dialog hit the cancel button / Escape-reject
    // and silently cancelled the whole run (observed 2026-08-19)
    if (task_.progressCancellable() && !cancel_connected_)
    {
        QPushButton* cancel_button = new QPushButton("Cancel");
        cancel_button->setObjectName("cancel_button");
        setCancelButton(cancel_button);

        connect(this, &QProgressDialog::canceled, this, &ReconstructorProgressDialog::cancelSlot);

        cancel_connected_ = true;
    }

    // run done: the cancel button closes the dialog
    if (task_.done())
        setCancelButtonText("OK");

    setLabelText(task_.progressText());
    setValue(task_.progressValue());

    if (task_.done())
        finished_ = true;
}

/**
 * "OK" after the run closes the dialog, "Cancel" during the run cancels it while a box is shown.
 */
void ReconstructorProgressDialog::cancelSlot()
{
    if (closing_)
        return;

    closing_ = true;

    // own run already done (a later run may be active) => only close
    if (finished_ || task_.done())
    {
        hide();
        deleteLater();
        return;
    }

    setLabelText("Cancelling");
    setCancelButton(nullptr);
    hide();

    QMessageBox msg_box(Dialogs::statusDialogParent());

    msg_box.setWindowTitle("Cancelling Reconstruction");
    msg_box.setText("Please wait ...");
    msg_box.setStandardButtons(QMessageBox::NoButton);
    msg_box.setWindowModality(Qt::ApplicationModal);
    // do not steal os focus from other applications when popping up
    msg_box.setAttribute(Qt::WA_ShowWithoutActivating, true);
    msg_box.show();

    Utils::Async::waitAndProcessEventsFor(50);

    task_.cancelRun(); // returns once the run has stopped

    msg_box.close();

    deleteLater();
}
