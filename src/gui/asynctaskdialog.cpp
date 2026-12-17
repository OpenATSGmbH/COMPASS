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

#include "asynctaskdialog.h"
#include "asynctask.h"
#include "dialogs.h"
#include "logger.h"
#include "traced_assert.h"

#include <future>

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QProgressBar>
#include <QLabel>
#include <QPushButton>

/**
*/
AsyncTaskDialog::AsyncTaskDialog(AsyncTask* task,
                                 bool auto_close,
                                 QWidget* parent)
:   QDialog    (parent    )
,   task_      (task      )
,   auto_close_(auto_close)
{
    traced_assert(task);

    setWindowTitle(task_->title());
    setMinimumWidth(500);
    // do not steal os focus from other applications when popping up
    setAttribute(Qt::WA_ShowWithoutActivating, true);

    createUI();
    updateState();

    connect(task, &AsyncTask::stateChanged, this, &AsyncTaskDialog::updateState, Qt::ConnectionType::QueuedConnection);

    updateProgress();
}

/**
*/
AsyncTaskDialog::~AsyncTaskDialog() = default;

/**
 * Runs the task asynchronously while the modal dialog is shown, centered over the main window unless a parent
 * is given. Returns whether the task is done.
*/
bool AsyncTaskDialog::run(AsyncTask& task,
                          bool auto_close,
                          QWidget* parent)
{
    AsyncTaskDialog dlg(&task, auto_close, parent ? parent : Dialogs::statusDialogParent());

    //start async task
    auto result = std::async(std::launch::async,
        [ &task ] ()
        {
            try
            {
                task.run();
                return task.taskState().isDone();
            }
            catch (const std::exception& e)
            {
                logerr << "exception '" << e.what() << "'";
                throw e;
            }
        });

    //run dialog
    dlg.exec();

    //wait for result (should not be needed)
    result.wait();

    return result.get();
}

/**
*/
void AsyncTaskDialog::createUI()
{
    QVBoxLayout* layout = new QVBoxLayout;
    setLayout(layout);

    progress_bar_ = new QProgressBar;
    layout->addWidget(progress_bar_);

    msg_label_ = new QLabel;
    msg_label_->setWordWrap(true);
    layout->addWidget(msg_label_);

    layout->addStretch(1);

    QHBoxLayout* button_layout = new QHBoxLayout;
    button_layout->addStretch(1);

    cancel_button_ = new QPushButton("");
    button_layout->addWidget(cancel_button_);

    setButtonCancel();

    layout->addLayout(button_layout);

    connect(cancel_button_, &QPushButton::pressed, this, &AsyncTaskDialog::cancelButtonPressed);
}

/**
*/
void AsyncTaskDialog::setProgressMin()
{
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(0);
}

/**
*/
void AsyncTaskDialog::setProgressMax()
{
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(100);
}

/**
*/
void AsyncTaskDialog::setProgressBusy()
{
    progress_bar_->setRange(0, 0);
}

/**
*/
void AsyncTaskDialog::setButtonCancel()
{
    cancel_button_->setText("Cancel");
    cancel_button_->setVisible(task_->canAbort());
}

/**
*/
void AsyncTaskDialog::setButtonClose()
{
    cancel_button_->setText("Close");
    cancel_button_->setEnabled(true);
    cancel_button_->setVisible(true);
}

/**
*/
void AsyncTaskDialog::setButtonCancelling()
{
    cancel_button_->setEnabled(false);
}

/**
*/
void AsyncTaskDialog::cancelButtonPressed()
{
    const auto& state = task_->taskState();

    if (state.isError())
    {
        //error => reject dialog and close
        reject();
    }
    else if (state.isDone())
    {
        //done (and no auto close) => accept dialog and close
        accept();
    }
    else if (state.isRunning())
    {
        //still running => cancel now (will trigger state update)
        task_->abort();
    }
}

/**
*/
void AsyncTaskDialog::updateProgress()
{
    const auto& progress = task_->taskProgress();

    //retrieve progress info
    int p     = -1;
    int step  = -1;
    int steps = -1;

    std::string msg;

    if (progress.flags & AsyncTaskProgress::Flags::Percent)
    {
        p = 100 * progress.percent;
    }
    if (progress.flags & AsyncTaskProgress::Flags::Steps)
    {
        if (p < 0)
            p = 100 * progress.stepsPercent();

        step  = progress.step;
        steps = progress.steps;
    }
    if (progress.flags & AsyncTaskProgress::Flags::Message)
    {
        msg = progress.message;
    }

    //config progress bar
    if (p >= 0)
    {
        if (progress_bar_->maximum() == 0)
            progress_bar_->setMaximum(100);
        progress_bar_->setValue(p);
    }
    else
    {
        setProgressBusy();
    }

    //config label
    QString txt = msg.empty() ? task_->defaultMessage() : QString::fromStdString(msg);

    if (steps > 0 && step >= 0)
        txt += " (Step " + QString::number(step) +  "/" + QString::number(steps) + ")";

    msg_label_->setText(txt);
}

/**
*/
void AsyncTaskDialog::updateState()
{
    const auto& state = task_->taskState();

    if (state.isAborting())
    {
        //set canceling and update ui
        msg_label_->setText("Cancelling task...");
        setProgressBusy();
        setButtonCancelling();
    }
    else if (state.isAborted())
    {
        msg_label_->setText("Task canceled");
        setProgressMax();

        //always close dialog
        reject();
    }
    else if (state.isError())
    {
        //set error message and update ui
        msg_label_->setText("Task failed: " + (state.error.empty() ? QString("Unknown error") : QString::fromStdString(state.error)));
        setProgressMax();
        setButtonClose();
    }
    else if (state.isRunning())
    {
        //normal progress update during run
        updateProgress();
    }
    else if (state.isDone())
    {
        //final progress update
        updateProgress();
        setProgressMax();

        //either directly accept or show close button
        if (auto_close_)
            accept();
        else
            setButtonClose();
    }
}
