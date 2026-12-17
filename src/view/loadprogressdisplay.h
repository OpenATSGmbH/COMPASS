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

#include <QObject>
#include <QPointer>

#include <vector>

class LoadController;
class QProgressDialog;

/**
 * Shows the progress of the view loads of a LoadController, created once by the UI host.
 * - the modal load progress dialog (deferred show, cancel), driven by the controller's load progress signals
 * - the busy dialog of asynchronous view processing outside a load cycle
 * - not present without a UI: the controller then only keeps its progress as data
 */
class LoadProgressDisplay : public QObject
{
    Q_OBJECT

public:
    LoadProgressDisplay(LoadController& controller,
                        QObject* parent = nullptr);
    virtual ~LoadProgressDisplay();

    // paints a dialog synchronously the moment it gets shown (see the filter install
    // sites): both dialogs appear via deferred shows, and the first paint event can
    // starve behind long queued work - the window then maps black for a second
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void loadProgressStartedSlot();
    void loadProgressChangedSlot();
    void loadProgressDoneSlot(bool drain);

    void viewProcessingStartedSlot();
    void viewProcessingDoneSlot();

    // the deferred tail of a done that arrived while Qt was executing inside
    // dialog_->setValue(): deletes the dialogs parked in stale_dialogs_. Called by the
    // setValue site right after setValue returned, so Qt has left the dialog for good
    // before its DeferredDelete can be delivered.
    void deleteStaleDialogs();

    LoadController& controller_;

    // QPointer, not unique_ptr: the dialog is parented to the active window, so Qt
    // deletes it together with that window (application shutdown, or the window closing
    // under a load). An owning pointer cannot see that and is left dangling, which a
    // late view completion then dereferences - the guarded pointer nulls itself instead.
    // Ownership is still ours in the normal path: the done slot closes and deletes it.
    QPointer<QProgressDialog> dialog_;

    // re-entrancy guard of the dialog_->setValue call site: QProgressDialog::setValue pumps
    // events for a modal dialog, so a load/view completion can re-enter the progress slot
    // from inside it. The guard ensures at most one setValue pump is ever on the stack;
    // nested calls only leave the controller's value, the single active pump paints the
    // final value. It also marks "Qt is currently executing inside dialog_": a done reached
    // through the pump must NOT deleteLater the dialog - a deleteLater posted from nested
    // event delivery carries an inflated scope level, so the pump still running inside
    // setValue delivers the DeferredDelete before setValue returns, and Qt then touches the
    // freed progress bar (crashed in QProgressBar::maximum on 2026-08-17 and again on
    // 2026-08-31). Such a done closes the dialog and parks it in stale_dialogs_; the setValue
    // site deletes it via deleteStaleDialogs() once setValue has returned.
    bool in_set_value_ = false;

    // dialogs whose done arrived while Qt was executing inside their setValue (see
    // in_set_value_): closed immediately there, deleted via deleteStaleDialogs() at
    // the setValue call site. QPointer for the same parenting reason as dialog_.
    std::vector<QPointer<QProgressDialog>> stale_dialogs_;

    // the interactive view-processing busy dialog; QPointer for the same parenting
    // reason as dialog_
    QPointer<QProgressDialog> busy_dialog_;
};
