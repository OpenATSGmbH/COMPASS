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

#include "loadprogressdisplay.h"
#include "loadcontroller.h"

#include "dialogs.h"

#include <QCoreApplication>
#include <QEvent>
#include <QProgressDialog>
#include <QTimer>

/**
 */
LoadProgressDisplay::LoadProgressDisplay(LoadController& controller,
                                         QObject* parent)
:   QObject    (parent    )
,   controller_(controller)
{
    connect(&controller_, &LoadController::loadProgressStartedSignal, this, &LoadProgressDisplay::loadProgressStartedSlot);
    connect(&controller_, &LoadController::loadProgressChangedSignal, this, &LoadProgressDisplay::loadProgressChangedSlot);
    connect(&controller_, &LoadController::loadProgressDoneSignal, this, &LoadProgressDisplay::loadProgressDoneSlot);

    connect(&controller_, &LoadController::viewProcessingStartedSignal, this, &LoadProgressDisplay::viewProcessingStartedSlot);
    connect(&controller_, &LoadController::viewProcessingDoneSignal, this, &LoadProgressDisplay::viewProcessingDoneSlot);
}

/**
 */
LoadProgressDisplay::~LoadProgressDisplay() = default;

/**
 */
bool LoadProgressDisplay::eventFilter(QObject* watched, QEvent* event)
{
    // synchronous paint on show, delivered to this one widget only - NOT a
    // processEvents(), which would interleave queued rt commands and other posted
    // work into the load lifecycle (see readme_loading.md on threshold pumping)
    if (event->type() == QEvent::Show)
    {
        auto* w = qobject_cast<QWidget*>(watched);
        if (w)
            w->repaint();
    }

    return QObject::eventFilter(watched, event);
}

/**
 * A load with something to load started: show the progress dialog (deferred).
 */
void LoadProgressDisplay::loadProgressStartedSlot()
{
    // a dialog still up belongs to a cycle whose done is still running (a new load started
    // inside its drain pump): end it as the superseded one, no drain (we are inside a pump)
    if (dialog_)
        loadProgressDoneSlot(/*drain=*/false);

    dialog_ = new QProgressDialog(QString::fromStdString(controller_.progressText()), "Cancel", 0, 100,
                                  Dialogs::statusDialogParent());
    dialog_->setWindowModality(Qt::ApplicationModal);
    // do not steal os focus from other applications when popping up
    dialog_->setAttribute(Qt::WA_ShowWithoutActivating, true);
    // deferred native show: with a value-driven dialog Qt arms the minimum-duration
    // timer on the first setValue and shows once it elapsed - a load finishing faster
    // never flashes the dialog. setValue(0) arms it right here; the force-show timer
    // fires through the event loop, which keeps running during a load (arrivals are
    // queued events)
    dialog_->setMinimumDuration(700);
    dialog_->setAutoClose(false);
    dialog_->setAutoReset(false);
    dialog_->setWindowTitle("Loading Data");

    connect(dialog_.data(), &QProgressDialog::canceled, &controller_, &LoadController::cancelLoad);

    // first paint runs synchronously when the deferred show fires (see eventFilter)
    dialog_->installEventFilter(this);

    dialog_->setValue(0);
}

/**
 * Load or view phase advanced: shows the controller's progress value and text.
 */
void LoadProgressDisplay::loadProgressChangedSlot()
{
    if (!dialog_)
        return;

    const QString text = QString::fromStdString(controller_.progressText());
    if (dialog_->labelText() != text)
        dialog_->setLabelText(text);

    // QProgressDialog::setValue() pumps the event loop for a modal dialog. A queued view
    // completion dispatched by that pump re-enters here and can end the whole cycle -
    // and Qt's setValue touches the dialog again after the pump returns, so destroying
    // it in between is a use after free inside Qt. Hence: a nested call does nothing
    // but leave its value for the outer call, and a done arriving while we are inside
    // setValue only closes the dialog and defers its deletion to deleteStaleDialogs()
    // below. See in_set_value_ in the header.
    if (in_set_value_)
        return;

    in_set_value_ = true;
    dialog_->setValue(static_cast<int>(controller_.progressValue()));
    in_set_value_ = false;

    deleteStaleDialogs();

    // the pump inside setValue may have ended the cycle (dialog_ cleared) or started
    // the next load (a different dialog) - re-check before touching it again
    if (!dialog_)
        return;

    // synchronous paint, not processEvents() - pumping queued events here lets queued RT
    // commands fire mid view-loop and break UI-test injection
    dialog_->repaint();
}

/**
 * Load cycle ended: close the dialog. drain pumps the event loop before closing, so a deferred
 * view redraw runs while the dialog is still up.
 */
void LoadProgressDisplay::loadProgressDoneSlot(bool drain)
{
    if (!dialog_)
        return;

    if (in_set_value_)
    {
        // Qt is still executing inside this dialog's setValue further up the stack
        // (this done was reached through the event pump inside it). Closing is
        // safe - it only hides the widget - but even deleteLater is NOT: posted
        // from nested event delivery it carries an inflated scope level, and the
        // pump still running inside setValue delivers the DeferredDelete before
        // setValue returns; Qt then touches the freed progress bar (crashed in
        // QProgressBar::maximum on 2026-08-17 and again on 2026-08-31). So close
        // now and defer the deletion to the setValue call site
        // (deleteStaleDialogs), which runs once Qt has fully left setValue. No
        // drain either: we are inside a pump already, which is flushing the very
        // events the drain is for.
        dialog_->close();
        stale_dialogs_.push_back(dialog_);
        dialog_.clear();
    }
    else
    {
        // the dialog of the ending cycle: a load starting inside the drain pump ends it
        // itself (see loadProgressStartedSlot) and puts its own dialog into dialog_, which
        // must stay up (QPointer: the nested deleteLater may already be delivered by the pump)
        QPointer<QProgressDialog> dialog = dialog_;

        if (drain)
            QCoreApplication::processEvents();

        if (dialog)
        {
            dialog->close();

            // deleteLater, NOT a synchronous delete: Qt may still be executing further
            // up the stack in dialog code that a synchronous delete would rip out
            // (e.g. the canceled() emit). Our pointer is cleared immediately, so
            // nothing on this side touches it again, and the object dies once the
            // event loop unwinds.
            dialog->deleteLater();
        }

        if (dialog_ == dialog)
            dialog_.clear();
    }
}

/**
 * Asynchronous view processing outside a load cycle started: show the busy dialog (deferred).
 */
void LoadProgressDisplay::viewProcessingStartedSlot()
{
    // indeterminate and modal: the point is blocking user interaction while workers
    // read view state, the bar itself is secondary
    busy_dialog_ = new QProgressDialog("Updating views...", QString(), 0, 0,
                                       Dialogs::statusDialogParent());
    busy_dialog_->setWindowModality(Qt::ApplicationModal);
    // do not steal os focus from other applications when popping up
    busy_dialog_->setAttribute(Qt::WA_ShowWithoutActivating, true);
    busy_dialog_->setCancelButton(nullptr);
    busy_dialog_->setMinimumDuration(0); // shown explicitly below
    busy_dialog_->setAutoClose(false);
    busy_dialog_->setAutoReset(false);
    busy_dialog_->setWindowTitle("Updating Views");

    // first paint runs synchronously when the deferred show fires (see eventFilter)
    busy_dialog_->installEventFilter(this);

    // deferred explicit show, so quick updates stay flicker free: an indeterminate
    // dialog never arms QProgressDialog's minimum-duration timer (only setValue
    // does), so relying on auto-show would never display it at all. QPointer
    // capture: the dialog may be gone again (or replaced by the load dialog) by the
    // time the timer fires
    QPointer<QProgressDialog> dialog = busy_dialog_;
    QTimer::singleShot(700, this, [ dialog ] ()
    {
        if (dialog)
            dialog->show();
    });
}

/**
 */
void LoadProgressDisplay::viewProcessingDoneSlot()
{
    if (!busy_dialog_)
        return;

    busy_dialog_->close();

    // deleteLater for the same reason as in loadProgressDoneSlot(): Qt may still be inside
    // the dialog further up the stack
    busy_dialog_->deleteLater();
    busy_dialog_.clear();
}

/**
 * The deferred tail of a done that arrived while Qt was executing inside
 * dialog_->setValue() (see the in_set_value_ branch in loadProgressDoneSlot()): the dialog
 * was closed and parked in stale_dialogs_ there; here it is finally deleted. Called by the
 * setValue site right after setValue returned, so Qt has left the dialog for good before
 * its DeferredDelete can be delivered.
 */
void LoadProgressDisplay::deleteStaleDialogs()
{
    for (auto& dialog : stale_dialogs_)
        if (dialog)
            dialog->deleteLater();

    stale_dialogs_.clear();
}
