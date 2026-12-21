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

#include "compass_view_export.h"

#include <QObject>

#include <memory>
#include <string>
#include <vector>

class ViewManager;
class LoadOperation;
class BusyScope;

/**
 * Owns the display-load UX state for a view load: the wait cursor and the two-phase
 * progress (load 0..50, view 50..100). A ViewManager collaborator - ViewManager drives it
 * at its dispatch points (begin on op-start, contentArrived per arrival, the view-phase
 * pair during the view loop, end on finish).
 *
 * The progress is kept as data (progressValue(), progressText()) and announced by the
 * load progress and view processing signals; the dialogs showing it are created by the UI
 * host (LoadProgressDisplay). Without a UI the load runs without any display.
 *
 * begin() is idempotent: it ends any prior cycle first, so a superseded load can never
 * leak a progress display or unbalance the cursor. It is driven from the operation's
 * startedSignal (after the engine's single-op wait), so the display/cursor are only
 * created once the load is actually the running one.
 *
 * The cycle is also tied to the operation itself: begin() subscribes to its finishedSignal
 * and closes the UX when the op ends as Cancelled. A cancelled op gets no view phase - and
 * an abandoned one (its source swapped away, e.g. resuming live over a paused load) never
 * reaches ViewManager's end() at all, since its signals are disconnected by then.
 */
class COMPASS_VIEW_API LoadController : public QObject
{
    Q_OBJECT

signals:
    void loadProgressStartedSignal();          // a load with something to load started (no display wanted: not emitted)
    void loadProgressChangedSignal();          // progressValue() / progressText() changed
    void loadProgressDoneSignal(bool drain);   // the load cycle ended, drain: see end()
    void viewProcessingStartedSignal();        // asynchronous view processing outside a load cycle started
    void viewProcessingDoneSignal();

public:
    LoadController(ViewManager& view_manager,
                   QObject* parent = nullptr);
    virtual ~LoadController();

    // op has started running (post-wait): announce the progress (sized from the op's target
    // set) + wait cursor, and subscribe to the op's dataChangedSignal to advance the load phase.
    // No progress display when dialogs are suppressed or there is nothing to load.
    void begin(const LoadOperation& op);

    void beginViewPhase(unsigned int num_views); // view loop starting: switch to 50..100
    // one view FINISHED updating (not merely dispatched - a view processing
    // asynchronously reports here once its work is committed)
    void advanceViewPhase();

    // busy state for asynchronous view processing OUTSIDE a load cycle (interactive
    // redraws and reloads): announced for an application-modal busy dialog, so the user
    // cannot mutate view state or close views while workers still read them - the same
    // protection the load dialog provides during a load. No-ops while a load cycle
    // is active (its own display covers that).
    void beginViewProcessing();
    void endViewProcessing();

    // suppress both progress displays (wait cursor stays): used during report export,
    // where each figure triggers a load + view processing cycle - the modal export
    // dialog already blocks user interaction, and the popping dialogs steal OS focus
    // from other applications
    void setDialogsSuppressed(bool suppressed) { dialogs_suppressed_ = suppressed; }
    // load finished: end the progress display + cursor. drain pumps the event loop before
    // closing, so a deferred view redraw runs while the dialog is still up (the normal
    // completion path); pass false when ending from inside another emit, where pumping
    // would re-enter.
    void end(bool drain = true);

    double progressValue() const { return value_; }                    // 0..100
    const std::string& progressText() const { return progress_text_; }

    void cancelLoad(); // cancels the running load (e.g. by the progress dialog)

private slots:
    // driven directly off the op's dataChangedSignal (un-guarded, so progress is immune to
    // ViewManager's re-entrancy deferral): advance the load phase per non-empty content
    void opDataChangedSlot(const std::vector<std::string>& names, bool reset, bool last);
    // op reached a terminal state: end the UX if it was cancelled (no view phase follows)
    void opFinishedSlot();

private:
    ViewManager& view_manager_;

    bool         progress_active_ {false}; // load progress announced and not done yet
    double       value_           {0.0};   // accumulator on a 0..100 scale
    std::string  progress_text_;
    unsigned int load_total_      {0};
    unsigned int view_total_      {0};

    std::unique_ptr<BusyScope> busy_; // wait cursor of the load cycle

    const LoadOperation*    op_ {nullptr}; // the running op (non-owning, valid for the cycle)
    QMetaObject::Connection op_conn_;      // op.dataChangedSignal -> opDataChangedSlot
    QMetaObject::Connection op_fin_conn_;  // op.finishedSignal    -> opFinishedSlot

    bool view_processing_active_ {false}; // view processing announced and not done yet
    bool progress_ending_        {false}; // load progress done being emitted (its display may still drain)

    bool dialogs_suppressed_ {false}; // see setDialogsSuppressed()
};
